// A referee for the tags an operation's result carries (decisions 77001 to 77004): it asks where things lie, never what the
// operation recorded, and says where the tags disagree. It judges one step at a time: after several, another body's face may
// lie where a tagged one was cut away, which is no fault.
using Kerf.Geometry;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>Where an operation puts what it was given: what is made of a sub-shape is judged by one of these and never by how near it is.</summary>
/// <param name="Map">The transformation of a copy (a mirror, a scale); null where nothing is moved.</param>
/// <param name="Judged">The kinds judged; a kind the operation moves by no known rule isn't.</param>
internal sealed record TagMoves(Transform3D? Map = null, params ShapeKind[] Judged)
{
    public static TagMoves None { get; } = new();

    /// <summary>A cut's tools give a tag to nothing the part already had (decision 77007).</summary>
    public static TagMoves Cut { get; } = new() { ToolsMake = true };

    public bool ToolsMake { get; init; }

    /// <summary>A sweep of a flat profile: each edge makes a side, each corner an edge, and only they.</summary>
    public TagSweep? Sweep { get; init; }

    /// <summary>Through sections: each edge makes the sides that hold it, each corner the edges through it. The losses of every
    /// section are warned of, none being a tool.</summary>
    public bool Sections { get; init; }

    /// <summary>Where the faces go (an offset, a shell, a draft): an edge or corner goes where they meet (<see cref="HistoryReferee"/>).</summary>
    public FaceMoves? Faces { get; init; }

    /// <summary>How far a round reaches from the edge or corner it takes away, where the operation rounds or chamfers; 0 where not.</summary>
    public double Rounds { get; init; }

    /// <summary>The edges the operation was asked to round; null where the test doesn't say. Another may be swallowed whole by the
    /// round of one of these, and lie nearer to it.</summary>
    public IReadOnlyList<Edge>? Picked { get; init; }

    public IEnumerable<ShapeKind> Kinds => Judged is { Length: > 0 } kinds ? kinds : [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face];
}

/// <summary>A sweep of a profile in the plane z = 0, told by taking a point back to where it left the profile.</summary>
/// <param name="Back">The point's place on the profile, and how far along the sweep it is.</param>
/// <param name="Low">Where the sweep starts.</param>
/// <param name="High">Where it ends.</param>
/// <param name="Lean">How far a side goes in or out for each unit along: a taper's tangent.</param>
/// <param name="Ends">Where along z the profile itself is in the result, with its tags.</param>
internal sealed record TagSweep(Func<Point3D, (Point3D Foot, double Along)> Back, double Low, double High, double Lean, params double[] Ends)
{
    public static TagSweep Up(double low, double high, params double[] ends) => new(p => (new(p.X, p.Y, 0), p.Z), low, high, 0, ends);

    /// <summary>About the y axis, of a profile on its positive side.</summary>
    public static TagSweep AboutY(double angle) =>
        new(p => (new(Math.Sqrt(p.X * p.X + p.Z * p.Z), p.Y, 0), angle >= 2 * Math.PI ? 0 : Math.Atan2(-p.Z, p.X)), 0, angle, 0, 0);
}

/// <summary>What the referee looked at, for the figures of a run.</summary>
internal sealed class TagTally
{
    /// <summary>Pieces of the result lying on something tagged, for each kind; how many have the tag; how many are said to be unknown.</summary>
    public Dictionary<ShapeKind, (int Due, int Has, int Unknown)> Pieces { get; } = [];

    public int Lost { get; set; }

    public int Unknown { get; set; }

    public int Asked { get; set; }

    public void Add(ShapeKind kind, bool has, bool unknown)
    {
        var (due, had, said) = Pieces.GetValueOrDefault(kind);
        Pieces[kind] = (due + 1, had + (has ? 1 : 0), said + (!has && unknown ? 1 : 0));
    }

    public override string ToString() =>
        string.Join("; ", Pieces.OrderBy(p => p.Key.ToString()).Select(p => $"{p.Key} {p.Value.Has}/{p.Value.Due} ({p.Value.Unknown} unknown)")) + $"; {Asked} tags given, {Lost} lost, {Unknown} unknown";
}

/// <summary>
/// What may and what must have the tags of what an operation was given, by geometry alone, worked out once for a step; then the
/// tags of its result are judged against it, or those of one with a fault planted.
/// </summary>
internal sealed class TagReferee
{
    private const double Near = 1e-5;

    // A sub-shape given, its tags, and the pieces of the result that must have them, may have them, or may where the tag is said to be unknown
    private sealed record Source(int Given, Shape Shape, string[] Tags)
    {
        public HashSet<int> Must { get; } = [];
        // As the first, where the tag is found at all: an operation may say it lost one that only its corner's new place shows
        public HashSet<int> IfTold { get; } = [];
        public HashSet<int> May { get; } = [];
        public HashSet<int> IfUnknown { get; } = [];
        public HashSet<int> Barred { get; } = [];
        // Those of its own kind that lie on it, for the figures
        public HashSet<int> On { get; } = [];
    }

    private readonly IReadOnlyList<ModelShape> _given;
    private readonly TagMoves _moves;
    private readonly List<(Shape Piece, List<Point3D> At, BoundingBox Box)> _pieces;
    private readonly List<Source> _sources = [];
    private readonly bool _copied;

    /// <summary>
    /// Every disagreement between the tags of <paramref name="made"/> and the geometry, one line each. The first of
    /// <paramref name="given"/> is the one the operation works on, whose losses it must warn of.
    /// </summary>
    public static List<string> Faults(IReadOnlyList<ModelShape> given, ModelShape made, TagMoves moves, TagTally? tally = null) =>
        new TagReferee(given, made, moves).Faults(made, tally);

    public TagReferee(IReadOnlyList<ModelShape> given, ModelShape made, TagMoves moves)
    {
        (_given, _moves) = (given, moves);
        var back = moves.Map?.Inverted();
        _copied = back is not null;
        _pieces = moves.Kinds.SelectMany(k => Of(made, k)).Select(p => (Piece: p, At: Samples(p) is var s && back is { } t ? [.. s.Select(q => q.Transformed(t))] : s))
            .Where(p => p.At.Count > 0).Select(p => (p.Piece, p.At, back is null ? Bounds(p.Piece) : Round(p.At))).ToList();
        for (int g = 0; g < given.Count; g++)
            _sources.AddRange(moves.Kinds.SelectMany(k => Of(given[g], k)).Select(s => new Source(g, s, given[g].TagsOf(s).ToArray())).Where(s => s.Tags.Length > 0));
        if (moves.Sweep is { } sweep)
            Swept(sweep);
        else
            InPlace();
        if (moves.Sections)
            Through();
        if (moves.Rounds > 0)
            Rounded();
        if (moves.Faces is { } faces)
            Moved(faces);
    }

    /// <summary>What the tags of the result, or of a copy of it with others, say that the geometry doesn't.</summary>
    public List<string> Faults(ModelShape made, TagTally? tally = null)
    {
        var faults = new List<string>();
        var warned = made.WarningHistory.Own;
        bool Said(DiagnosticCode code, string tag) => warned.Any(w => w.Code == code && w.Ids.Contains(tag));
        var codes = new Dictionary<string, DiagnosticCode?>();
        DiagnosticCode? CodeOf(string tag) => codes.TryGetValue(tag, out var c) ? c : codes[tag] = made.Tagged(tag).Error?.Code;
        var tags = _pieces.Select(p => made.TagsOf(p.Piece).ToHashSet()).ToList();
        var due = new HashSet<(int Piece, string Tag)>();
        var barred = new HashSet<(int Piece, string Tag)>();
        foreach (var source in _sources)
            foreach (var tag in source.Tags)
            {
                bool unknown = CodeOf(tag) == ModelingDiagnostics.TagUnknown;
                due.UnionWith(source.May.Concat(source.Must).Concat(source.IfTold).Concat(unknown ? source.IfUnknown : []).Select(i => (i, tag)));
                barred.UnionWith(source.Barred.Select(i => (i, tag)));
                foreach (int i in source.On)
                    tally?.Add(source.Shape.Type, tags[i].Contains(tag), unknown);
                if (!unknown)
                    faults.AddRange((CodeOf(tag) is null ? source.Must.Union(source.IfTold) : source.Must).Where(i => !tags[i].Contains(tag)).Select(i =>
                        $"{Name(_pieces[i].Piece)} {(source.On.Contains(i) ? "lies on" : "is made from")} {Name(source.Shape)}, tagged {tag}, and hasn't the tag ({made.Tagged(tag).Error?.Message ?? "found elsewhere"})"));
            }
        // Each tag given is on something, or its going is said
        for (int g = 0; g < _given.Count; g++)
        {
            bool main = _moves.Sections || g == 0;
            foreach (var tag in _given[g].Tags)
            {
                var code = CodeOf(tag);
                if (tally is not null)
                {
                    tally.Asked++;
                    tally.Lost += code == ModelingDiagnostics.TagNotFound ? 1 : 0;
                    tally.Unknown += code == ModelingDiagnostics.TagUnknown ? 1 : 0;
                }
                if (code is null || code == ModelingDiagnostics.TagUnknown && (!main || Said(ModelingDiagnostics.TagUnknown, tag) || _given[g].Tagged(tag).IsFailure))
                    continue;
                if (code != ModelingDiagnostics.TagNotFound)
                    faults.Add($"{tag}: {code?.Value}, without a warning");
                else if (main && !Said(ModelingDiagnostics.TagLost, tag))
                    faults.Add($"{tag} went without a warning: {made.Tagged(tag).Error!.Message}");
                else if (!main && Said(ModelingDiagnostics.TagLost, tag) && !_given[0].Tags.Contains(tag))
                    faults.Add($"{tag} was a tool's, and its loss is warned of");
            }
        }
        for (int i = 0; i < _pieces.Count; i++)
            foreach (var tag in tags[i])
                if (!due.Contains((i, tag)) && (barred.Contains((i, tag)) || !Overlaps(_pieces[i].Piece, tag)))
                    faults.Add($"{Name(_pieces[i].Piece)} has the tag {tag} and lies on nothing that had it");
        return faults;
    }

    // ---- where things go ----

    // What stays where it was, whole or in pieces: a piece that lies on a sub-shape must have its tag; one that shares less may,
    // as the corner of a merged face does. A cut's part had some already, which its tools' tags may not be on
    private void InPlace()
    {
        var had = _moves.ToolsMake ? _moves.Kinds.SelectMany(k => Of(_given[0], k)).Select(s => (Shape: s, Box: Bounds(s).Enlarged(1e-3))).ToList() : [];
        foreach (var source in _sources)
        {
            // A face that is moved isn't where it was, but for a shell's, which stay as its walls
            if (source.Shape.Type == ShapeKind.Face && _moves.Faces is { Keeps: false } faces && (faces.Offsets((Face)source.Shape) != 0 || faces.Tilted?.Invoke((Face)source.Shape) is not null))
                continue;
            var box = Bounds(source.Shape).Enlarged(1e-3);
            for (int i = 0; i < _pieces.Count; i++)
            {
                var (piece, at, where) = _pieces[i];
                if (piece.Type != source.Shape.Type || box.Disjoint(where))
                    continue;
                // A sliver's points are all in a line: it is a copy's where each lies wholly on the other
                bool lies = Lies(at, source.Shape) || _copied && piece.Type == ShapeKind.Face && at.All(p => Away(source.Shape, p) <= Near)
                    && Samples(source.Shape) is { Count: > 0 } own && own.All(p => Away(piece, p.Transformed(_moves.Map!.Value)) <= Near);
                if (lies && source.Given > 0 && had.Any(h => h.Shape.Type == piece.Type && !h.Box.Disjoint(where) && Lies(at, h.Shape)))
                    source.Barred.Add(i);
                else if (lies)
                {
                    source.On.Add(i);
                    source.Must.Add(i);
                }
                // All of it in a piece made of it and others; not a tool's, whose piece may be the part's grown
                else if (!_copied && !(_moves.ToolsMake && source.Given > 0) && Holds(piece, source.Shape))
                    source.Must.Add(i);
                else if (Touches(source.Shape, piece, at, !_copied))
                    source.May.Add(i);
            }
            // Still there whole, it isn't in a longer piece as well: that is another solid's, grown past it
            if (source.On.Any(i => Holds(_pieces[i].Piece, source.Shape)))
                foreach (int i in source.Must.Where(i => !source.On.Contains(i)).ToList())
                {
                    source.Must.Remove(i);
                    source.IfUnknown.Add(i);
                }
        }
    }

    private void Swept(TagSweep sweep)
    {
        var backs = _pieces.Select(p => p.At.Select(sweep.Back).ToList()).ToList();
        foreach (var source in _sources)
            for (int i = 0; i < _pieces.Count; i++)
            {
                var (piece, at, _) = _pieces[i];
                if (piece.Type == source.Shape.Type)
                {
                    foreach (double end in sweep.Ends)
                    {
                        List<Point3D> there = end == 0 ? at : [.. at.Select(p => p - new Vector3D(0, 0, end))];
                        if (Lies(there, source.Shape))
                        {
                            source.On.Add(i);
                            source.Must.Add(i);
                        }
                        else if (Holds(piece, source.Shape, new(0, 0, end)))
                            source.Must.Add(i);
                        else if (Touches(source.Shape, piece, there, true, new(0, 0, end)))
                            source.May.Add(i);
                    }
                    continue;
                }
                if (Rank(piece) != Rank(source.Shape) + 1)
                    continue;
                // The points of it that the sub-shape passes through
                var on = Enumerable.Range(0, at.Count).Where(k => backs[i][k] is var (foot, along) && along > sweep.Low - Near && along < sweep.High + Near
                    && Passes(source.Shape, foot, along)).Select(k => at[k]).ToList();
                if (source.Shape.Type == ShapeKind.Vertex ? on.Count == at.Count : on.Count >= (at.Count + 4) / 5 && (on.Count < 3 || !InLine(on)))
                    source.Must.Add(i);
                else if (source.Shape.Type == ShapeKind.Edge && on.Count > 0)
                    source.May.Add(i);
            }

        bool Passes(Shape source, Point3D foot, double along)
        {
            double off = Math.Abs(along * sweep.Lean);
            if (source.Type == ShapeKind.Edge || off == 0)
                return Math.Abs(Away(source, foot) - off) <= Near;
            // Where two sides lean, their corner is as far from each side's edge as they are, on the line they share
            // One closed edge's own corner stays beside it
            var ends = _sources.Where(s => s.Shape.Type == ShapeKind.Edge && TopoUtil.Unique(s.Shape, ShapeKind.Vertex).Any(v => v.IsSame(source))).ToList();
            return ends.Count is 1 or 2 && Away(source, foot) <= (ends.Count == 1 ? off : 4 * off) + Near && ends.All(e => Math.Abs(OffLine((Edge)e.Shape, foot) - off) <= Near);
        }
    }

    // From the line or circle an edge is on: a corner leans past the edge's own end
    private static double OffLine(Edge edge, Point3D p)
    {
        if (edge.GeometryKind == GeometryKind.Circle)
            return Math.Abs(p.DistanceTo(edge.ArcCenter!.Value) - edge.Radius!.Value);
        var (a, along) = (edge.PositionAt(0), edge.PositionAt(1) - edge.PositionAt(0));
        return (p - a).Cross(along).Magnitude / along.Magnitude;
    }

    // A side holds all of a section's edge, and an edge along the loft the section's corner; the sections' own faces and edges aren't made
    private void Through()
    {
        var made = Enumerable.Range(0, _pieces.Count).Where(i => !_given.SelectMany(g => Of(g, _pieces[i].Piece.Type)).Any(g => Lies(_pieces[i].At, g))).ToList();
        foreach (var source in _sources)
            foreach (int i in made)
                // A closed edge may be cut in two, each part a side of its own: a side beside the edge shares only its end
                if (Rank(_pieces[i].Piece) == Rank(source.Shape) + 1 && Samples(source.Shape) is var at && at.Count(p => Away(_pieces[i].Piece, p) <= Near) is var on && on > 0)
                    (on == at.Count || on > 1 ? source.Must : source.May).Add(i);
    }

    // The patch where rounds meet may be of the nearest edge too, as builders tie it to either: a tag planted on it is missed.
    // A round is a new face, of the edge it is nearest: of one rounded away, as an edge still there made none. A corner's is of
    // the corner nearest. In a sketch the corner's round is an edge
    private void Rounded()
    {
        var solid = _given[0];
        var made = Enumerable.Range(0, _pieces.Count).Where(i => _pieces[i].Piece.Type != ShapeKind.Vertex
            && !Of(solid, _pieces[i].Piece.Type).Any(g => !Bounds(g).Enlarged(1e-3).Disjoint(_pieces[i].Box) && Lies(_pieces[i].At, g))).ToList();
        var rounds = made.Where(i => _pieces[i].Piece.Type == ShapeKind.Face).ToList();
        var left = Enumerable.Range(0, _pieces.Count).Where(i => _pieces[i].Piece.Type == ShapeKind.Edge).ToList();
        var rims = _sources.Where(s => s.Shape.Type == ShapeKind.Edge && !left.Any(i => Samples(s.Shape).Count(p => Away(_pieces[i].Piece, p) <= Near) > 1)).ToList();
        if (_moves.Picked is { } picked)
        {
            var run = RunOn([.. rims.Select(r => r.Shape)], picked);
            rims = [.. rims.Where(r => run.Any(e => e.IsSame(r.Shape)))];
        }
        foreach (var rim in rims)
        {
            // How many of the edge's points each new face is the nearest to
            var nearest = new int[_pieces.Count];
            foreach (var p in Samples(rim.Shape))
            {
                var away = rounds.Select(i => (Piece: i, By: Away(_pieces[i].Piece, p))).ToList();
                if (away.Count == 0 || away.Min(a => a.By) is var least && least >= _moves.Rounds)
                    continue;
                foreach (var (i, by) in away.Where(a => a.By <= least + Near))
                    nearest[i]++;
            }
            foreach (int i in rounds)
                if (nearest[i] > 0 || _pieces[i].At.All(p => Away(rim.Shape, p) <= _moves.Rounds) && !rims.Any(r => r != rim && Mean(r.Shape, _pieces[i].At) < Mean(rim.Shape, _pieces[i].At) - Near))
                    rim.May.Add(i);
            // Nearest to most of the edge, one face alone, that has a side on each face the edge was between, as a corner's patch
            // hasn't: it is the edge's round
            if (Array.FindAll(nearest, n => n > 0) is [>= 4] && Array.FindIndex(nearest, n => n > 0) is var only
                && Of(solid, ShapeKind.Face).Where(f => TopoUtil.Unique(f, ShapeKind.Edge).Any(e => e.IsSame(rim.Shape))).All(f =>
                    TopoUtil.Unique(_pieces[only].Piece, ShapeKind.Edge).Any(e => !((Edge)e).IsDegenerate && Samples(e).All(p => Away(f, p) <= Near))))
                rim.Must.Add(only);
        }
        // A solid's corner makes the patch where rounds meet, if it is gone or the patch, no edge's round, comes to it
        bool flat = !Of(solid, ShapeKind.Solid).Any();
        var corners = _sources.Where(s => s.Shape.Type == ShapeKind.Vertex).ToList();
        foreach (int i in made.Where(i => flat || _pieces[i].Piece.Type == ShapeKind.Face))
        {
            // It may swallow several
            if (!flat)
            {
                foreach (var gone in corners.Where(c => Away(_pieces[i].Piece, ((Vertex)c.Shape).Point) is var by
                             && (c.On.Count == 0 ? by <= _moves.Rounds / 4 : by <= Near && !rims.Any(r => r.Must.Contains(i)))))
                    gone.May.Add(i);
                continue;
            }
            var near = corners.Select(c => (Corner: c, By: Mean(c.Shape, _pieces[i].At))).Where(c => c.By <= _moves.Rounds).ToList();
            foreach (var (corner, by) in near.Where(c => c.By <= near.Min(n => n.By) + Near))
                (_pieces[i].Piece.Type == ShapeKind.Edge ? corner.Must : corner.May).Add(i);
        }
    }

    private void Moved(FaceMoves faces)
    {
        // A rounded face goes no further than its edges
        faces = faces with { Tight = faces.Rounded };
        var asEach = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var went = HistoryReferee.Went(_given[0].Shape, faces);
        // Where the faces meet with no round between them
        var meet = faces.Rounded ? HistoryReferee.Went(_given[0].Shape, faces with { Rounded = false, Tight = false }) : went;
        double by = Of(_given[0], ShapeKind.Face).Max(f => Math.Abs(faces.Offsets((Face)f)));
        var around = _sources.ToDictionary(s => s, s => Of(_given[0], ShapeKind.Face).Count(f => TopoUtil.Unique(f, s.Shape.Type).Any(x => x.IsSame(s.Shape))));
        foreach (var source in _sources)
            for (int i = 0; i < _pieces.Count; i++)
            {
                var (piece, at, _) = _pieces[i];
                if (piece.Type == source.Shape.Type)
                {
                    if (source.On.Contains(i))
                        continue;
                    if (source.Shape.Type == ShapeKind.Face)
                    {
                        double off = faces.Offsets((Face)source.Shape);
                        if (off != 0 && !faces.Keeps && AsEach(source.Shape).Any(f => Faces(at, f, off)))
                        {
                            source.On.Add(i);
                            source.Must.Add(i);
                        }
                        else if (faces.Tilted?.Invoke((Face)source.Shape) is not null)
                        {
                            if (Nearest(source.Shape, at))
                                source.Must.Add(i);
                        }
                        // Further along its surface than the face went
                        else if ((!faces.Keeps || off == 0 || source.On.Count == 0) && Nearest(source.Shape, at))
                            source.May.Add(i);
                    }
                    // A seam goes straight out from its one face, which has many other edges on it
                    else if (went(source.Shape, piece, at) && (source.Shape.Type != ShapeKind.Edge || around[source] != 1 || at.Count(p => Math.Abs(Away(source.Shape, p) - by) <= Near) >= (faces.Rounded ? at.Count : 2) && !(faces.Rounded && AtACorner(source.Shape, at))))
                        // One of its own kind made from it has its tag only where it is gone itself, it is said that not all is
                        // known, or it is an edge or corner that more faces meet at than one solid's, which came apart
                        (source.On.Count == 0 || !faces.Keeps && around[source] > (source.Shape.Type == ShapeKind.Edge ? 2 : 3)
                            ? meet(source.Shape, piece, at) && Alone(source.Shape, piece, at) ? source.IfTold : Closest(source.Shape, piece, at) ? source.May : source.IfUnknown : source.IfUnknown).Add(i);
                }
                // The round an offset puts at an edge or corner is just so far from it, and an edge's from no corner alone
                else if (faces.Rounded && Rank(piece) > Rank(source.Shape) && at.All(p => Math.Abs(Away(source.Shape, p) - by) <= Near)
                         && !(source.Shape.Type == ShapeKind.Edge && AtACorner(source.Shape, at)))
                    source.Must.Add(i);
                // One that runs on past its edge's end, to another's: still round the edge's line
                else if (faces.Rounded && piece.Type == ShapeKind.Face && source.Shape.Type == ShapeKind.Edge && ((Edge)source.Shape).GeometryKind == GeometryKind.Line && at.All(p => Math.Abs(OffLine((Edge)source.Shape, p) - by) <= Near)
                         && at.Count(p => Math.Abs(Away(source.Shape, p) - by) <= Near) * 2 >= at.Count)
                    source.Must.Add(i);
                // One the offset could only fit is as far off as its tolerance says
                else if (faces.Rounded && source.Shape.Type == ShapeKind.Vertex && piece.Type == ShapeKind.Edge
                         && at.All(p => Math.Abs(Away(source.Shape, p) - by) <= Math.Min(1e-3, Math.Max(Near, ((Edge)piece).Tolerance))))
                    source.May.Add(i);
                // An opening's rim cuts the round of an edge that ends there: beside the corner, on the opened face's surface
                else if (faces.Rounded && faces.Keeps && source.Shape.Type == ShapeKind.Vertex && piece.Type == ShapeKind.Edge && OnARim(source.Shape, at))
                    source.May.Add(i);
            }
        // A corner's round is a face, and the edges and corners round it those of the edges it is between. Where it has none, as
        // the end of a closed edge or one part of a hollow, any of them may be its own, one or several
        foreach (var corner in _sources.Where(s => faces.Rounded && s.Shape.Type == ShapeKind.Vertex))
        {
            var round = corner.Must.Concat(corner.IfTold).Concat(corner.May).Where(i => _pieces[i].Piece.Type != ShapeKind.Face && !corner.On.Contains(i)).ToList();
            bool face = corner.Must.Any(i => _pieces[i].Piece.Type == ShapeKind.Face);
            foreach (var set in (HashSet<int>[])[corner.Must, corner.IfTold, corner.May])
                set.ExceptWith(round);
            // A cone's tip has the end of the cone's seam too
            (face && around[corner] > 1 ? corner.IfUnknown : corner.May).UnionWith(round);
        }

        // A face as each solid has it: one that two share faces both ways, and comes apart into two
        List<Face> AsEach(Shape face)
        {
            if (!asEach.TryGetValue(face, out var each))
                asEach[face] = each = [.. Of(_given[0], ShapeKind.Solid).SelectMany(s => TopoUtil.Unique(s, ShapeKind.Face)).Where(f => f.IsSame(face)).DefaultIfEmpty(face).Select(f => (Face)f)];
            return each;
        }

        bool AtACorner(Shape edge, List<Point3D> at) => TopoUtil.Unique(edge, ShapeKind.Vertex).Any(v => at.All(p => Math.Abs(Away(v, p) - by) <= Near));

        bool OnARim(Shape corner, List<Point3D> at)
        {
            foreach (var open in Of(_given[0], ShapeKind.Face).Where(f => faces.Offsets((Face)f) == 0 && TopoUtil.Unique(f, ShapeKind.Vertex).Any(v => v.IsSame(corner))))
            {
                var off = HistoryReferee.Off((Face)open, faces);
                double own = Mean(corner, at);
                if (at.All(p => Math.Abs(off(p)) <= Near && Away(corner, p) >= by - Near) && at.Min(p => Away(corner, p)) <= 2 * by
                    && !TopoUtil.Unique(open, ShapeKind.Vertex).Any(v => Mean(v, at) < own - Near))
                    return true;
            }
            return false;
        }

        // Whether nothing else given could have gone to a piece, which is beside it, as another piece where the same two surfaces
        // meet again isn't; and it is no closed edge's one corner, which may be put elsewhere
        bool Alone(Shape source, Shape piece, List<Point3D> at) => at.All(p => Away(source, p) <= 2 * by + Near) && HistoryReferee.ClosedEdgeOf(_given[0].Shape, source) is null
            && !Of(_given[0], source.Type).Any(s => !s.IsSame(source) && went(s, piece, at));

        // Whether what isn't alone in reaching a piece may be its source: no other that could have gone there is nearer, or it could
        // have gone to no nearer piece, as where several in a line are merged: along an edge's own line, none nearer by more than the
        // faces at its end moved, which may cut a short one's place off the merged one. A rounded offset's corner always may: which of several
        // near it was put to isn't shown by where it is, so a tag planted on a neighbour's is missed there
        bool Closest(Shape source, Shape piece, List<Point3D> at) => source.Type == ShapeKind.Vertex && faces.Rounded
            || Mean(source, at) is var own && !Of(_given[0], source.Type).Any(s => !s.IsSame(source) && Mean(s, at) < own - Near && went(s, piece, at))
            || Samples(source) is var from && Mean(piece, from) is var to
                && !_pieces.Any(p => p.Piece.Type == piece.Type && !p.Piece.IsSame(piece) && Mean(p.Piece, from) < to - (source.Type == ShapeKind.Edge && ((Edge)source).GeometryKind == GeometryKind.Line && at.All(q => OffLine((Edge)source, q) <= Near) ? by : 0) - Near && went(source, p.Piece, p.At));

        // Whether a piece lies wholly on the surface a face went to: of the faces whose surfaces it lies on, this is the nearest
        bool Nearest(Shape source, List<Point3D> at)
        {
            bool On(Shape f)
            {
                try
                {
                    return AsEach(f).Select(g => HistoryReferee.Off(g, faces)).Any(off => at.All(p => Math.Abs(off(p)) <= Near));
                }
                catch (InvalidOperationException)
                {
                    return false;
                }
            }
            return On(source) && Mean(source, at) is var own && !Of(_given[0], ShapeKind.Face).Any(f => !f.IsSame(source) && Mean(f, at) < own - Near && On(f));
        }
    }

    // Looked at closely before it is faulted: two faces may share less than the points spread over them find
    private bool Overlaps(Shape piece, string tag) => piece.Type == ShapeKind.Face && !_copied && _moves.Faces is null
        && _given.SelectMany(g => Of(g, ShapeKind.Face).Where(f => g.TagsOf(f).Contains(tag))).Any(f => Spread((Face)piece, 60).Where(p => Away(f, p) <= Near).ToList() is { Count: > 0 } hit && (OnePlane(f, piece) || !InLine(hit, 1e-2)));

    private static IEnumerable<Point3D> Spread(Face face, int n) =>
        from i in Enumerable.Range(0, n) from j in Enumerable.Range(0, n)
        let p = TopoUtil.FacePosition(face, (i + 0.47) / n, (j + 0.53) / n) where Inside(face, p) select p;

    // One that can't be told from outside isn't used
    private static bool Inside(Face face, Point3D p) => face.IsOnFace(p, 1e-6).TryGetValue(out bool on) && on;

    // Asked of the kernel, so that a distance not proved the least is no warning; a fault of the measure is far from everything
    private static double Away(Shape shape, Point3D p) =>
        Kerf.Measurement.MeasureOperations.Distance(shape, Kerf.Construction.ShapeFactory.VertexAt(p)).TryGetValue(out var d) ? d.Value : double.PositiveInfinity;

    // The edges picked with those that run on smoothly from them, as a round does
    private static List<Shape> RunOn(List<Shape> gone, IReadOnlyList<Edge> picked)
    {
        var run = gone.Where(e => picked.Any(p => ((Shape)p).IsSame(e))).ToList();
        for (int i = 0; i < run.Count; i++)
            foreach (var next in gone.Where(e => !run.Any(r => r.IsSame(e))).ToList())
                if (Ends(run[i]).Any(a => Ends(next).Any(b => a.At.IsSame(b.At) && a.Way.Dot(b.Way) < -0.98)))
                    run.Add(next);
        return run;

        // Each end of an edge, and the way the edge leaves it
        static IEnumerable<(Shape At, Vector3D Way)> Ends(Shape edge) => TopoUtil.Unique(edge, ShapeKind.Vertex).Select(v =>
        {
            var at = ((Vertex)v).Point;
            var way = (((Edge)edge).PositionAt(0.02) is var a && ((Edge)edge).PositionAt(0.98) is var b && a.DistanceTo(at) < b.DistanceTo(at) ? a : b) - at;
            return (v, way / way.Magnitude);
        });
    }

    private static double Mean(Shape shape, List<Point3D> at) => at.Average(p => Away(shape, p));

    private static int Rank(Shape s) => s.Type switch { ShapeKind.Vertex => 0, ShapeKind.Edge => 1, _ => 2 };

    private static List<Shape> Of(ModelShape shape, ShapeKind kind) =>
        [.. TopoUtil.Unique(shape.Shape, kind).Where(s => kind != ShapeKind.Edge || !((Edge)s).IsDegenerate)];

    private static BoundingBox Bounds(Shape shape) => Kerf.Measurement.MeasureOperations.Bounds(shape, optimal: false).Value;

    private static BoundingBox Round(List<Point3D> at) => at.Count == 0 ? default
        : new(new(at.Min(p => p.X), at.Min(p => p.Y), at.Min(p => p.Z)), new(at.Max(p => p.X), at.Max(p => p.Y), at.Max(p => p.Z)));

    /// <summary>A vertex's point, five inside an edge, up to fourteen spread inside a face.</summary>
    internal static List<Point3D> Samples(Shape shape)
    {
        if (shape.Type == ShapeKind.Vertex)
            return [((Vertex)shape).Point];
        if (shape.Type == ShapeKind.Edge)
            return [.. Middles.Select(t => ((Edge)shape).PositionAt(t))];
        var points = new List<Point3D>();
        foreach (int n in (int[])[7, 23])
        {
            points.Clear();
            for (int q = 0; q < n * n && points.Count < 14; q++)
            {
                int cell = q * 19 % (n * n);
                var p = TopoUtil.FacePosition((Face)shape, (cell / n + 0.47) / n, (cell % n + 0.53) / n);
                if (Inside((Face)shape, p))
                    points.Add(p);
            }
            if (points.Count >= 4)
                break;
        }
        return points;
    }

    // Whether a piece lies on what was given: all of a vertex or edge; a fifth of a face's points, not all in a line
    private static bool Lies(List<Point3D> at, Shape source)
    {
        var hit = at.Where(p => Away(source, p) <= Near).ToList();
        if (source.Type != ShapeKind.Face)
            return hit.Count == at.Count;
        if (hit.Count < Math.Max(1, (at.Count + 4) / 5))
            return false;
        return hit.Count < 3 || !InLine(hit);
    }

    private static bool OnePlane(Shape a, Shape b) => ((Face)a).GeometryKind == GeometryKind.Plane && ((Face)b).GeometryKind == GeometryKind.Plane
        && Math.Abs(((Face)a).NormalAt().Dot(((Face)b).NormalAt())) > 1 - 1e-9;

    private static bool InLine(List<Point3D> points, double slack = 1e-3)
    {
        var a = points[0];
        var along = points.MaxBy(p => p.DistanceTo(a)) - a;
        return points.All(p => (p - a).Cross(along).Magnitude <= slack * along.Magnitude);
    }

    // Whether all of a source, moved by a vector or not, is in a piece
    private static bool Holds(Shape piece, Shape source, Vector3D by = default) =>
        source.Type != ShapeKind.Vertex && Samples(source) is { Count: >= 3 } at && at.All(p => Away(piece, p + by) <= Near)
        && (source.Type == ShapeKind.Edge || OnePlane(piece, source) || !InLine(at, 1e-2));

    // Whether they share anything: points of the one on the other, either way, the source moved by a vector or not. Not asked of
    // a copy, which must be all there
    private static bool Touches(Shape source, Shape piece, List<Point3D> at, bool still, Vector3D by = default) =>
        source.Type == ShapeKind.Edge ? Runs((Edge)piece, source, -by) || still && Runs((Edge)source, piece, by)
        : source.Type == ShapeKind.Vertex ? at.Any(p => Away(source, p) <= Near)
        : Area(source, piece, at.Where(p => Away(source, p) <= Near), () => Spread((Face)piece, 30).Select(p => p - by).Where(p => Away(source, p) <= Near))
          || still && Area(piece, source, Samples(source).Where(p => Away(piece, p + by) <= Near), () => Spread((Face)source, 30).Where(p => Away(piece, p + by) <= Near));

    // Whether two faces share more than a line, as a plane shares with the cylinder it runs on into: by the points of the one found
    // on the other, looked for more closely where there are some, but too few to say. Two planes that are one there share a face
    // however thin
    private static bool Area(Shape on, Shape of, IEnumerable<Point3D> few, Func<IEnumerable<Point3D>> many)
    {
        var hit = few.ToList();
        return hit.Count > 0 && (OnePlane(on, of) || hit.Count >= 3 && !InLine(hit, 1e-2) || many().ToList() is { Count: >= 3 } more && !InLine(more, 1e-2));
    }

    // Whether an edge lies on another at any of its points and just beside it: one that only crosses doesn't
    private static bool Runs(Edge edge, Shape on, Vector3D by) => Middles.Any(t => Away(on, edge.PositionAt(t) + by) <= Near && Away(on, edge.PositionAt(t + 0.004) + by) <= Near);

    private static readonly double[] Middles = [0.13, 0.31, 0.5, 0.71, 0.89];

    // Whether a piece is the source moved out by a distance: a fifth of its points are that far from inside the source, on its
    // outer side, not all in a line, as those of a face square to it are
    private static bool Faces(List<Point3D> at, Face source, double by)
    {
        var rim = (Shape)TopoUtil.MakeCompound(Of(source).ToList());
        var hit = at.Where(p => Math.Abs(Away(source, p) - Math.Abs(by)) <= Near && Away(rim, p) > Math.Abs(by) + 1e-5 && OnSide(source, p, by)).ToList();
        return hit.Count >= Math.Max(1, (at.Count + 4) / 5) && (hit.Count < 3 || !InLine(hit));
    }

    private static IEnumerable<Shape> Of(Face face) => TopoUtil.Unique(face, ShapeKind.Edge).Where(e => !((Edge)e).IsDegenerate);

    private static bool OnSide(Face source, Point3D p, double by)
    {
        var on = Kerf.Measurement.MeasureOperations.Distance(source, Kerf.Construction.ShapeFactory.VertexAt(p)).Value.Solutions[0].PointOnA;
        return (p - on).Dot(source.NormalAt(on)) * by > 0;
    }

    internal static string Name(Shape s)
    {
        var c = Bounds(s) is var b ? b.Center : default;
        string kind = s.Type == ShapeKind.Face ? ((Face)s).GeometryKind.ToString() : s.Type == ShapeKind.Edge ? ((Edge)s).GeometryKind.ToString() : "";
        return FormattableString.Invariant($"{kind}{s.Type}@({c.X:0.###}, {c.Y:0.###}, {c.Z:0.###})");
    }
}
