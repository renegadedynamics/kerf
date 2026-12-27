// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// Rounds that meet at a corner of four edges or more, unless every edge there is rounded by one radius (lane MEC; decisions 87302, 87304 and
/// 87305), when the ball's skin is left. Such a corner is their
/// mitre, as at three edges: each round goes on as if it were alone, and the solid keeps what both leave (or, between concave edges, what
/// either adds). OCCT fills it with a plate instead. ChFi3d ends one round alone rightly there, across as many faces as
/// it meets, so the rounds are shared out between runs of ChFi3d in which no two meet at such a corner, and the runs' results are put in common
/// (or fused). One Boolean finds the mitre and where it ends, on any of the faces between, for faces and radii of any kind.
/// </summary>
internal static partial class FilletLimits
{
    // Counted for the tests: fillets made this way
    internal static long s_manyEdgeMitres;

    // The same: fillets whose corner built as the ball leaves it didn't hold together, and that have OCCT's patch
    internal static long s_ballCornersLeft;

    // For the tests, on this thread: take every such corner for one that didn't
    [ThreadStatic]
    internal static bool s_ballCornersFail;

    // More runs than this and ChFi3d's own fillet stands: a corner takes as many as it has rounds, a loop through corners two or three
    private const int MostMitreRuns = 12;

    // The most work, in the faces of one input times those of the other over the Booleans, on results that didn't hold to every run, past which the
    // order asked isn't tried after the shape's. In work, not in time, so that the result is the same on any machine
    private const int MostWorkInVain = 800;

    // Of the smallest radius: a run looser than this, as one that ends in a patch, isn't used where a nearly smooth edge meets a rounded one, which
    // ChFi3d rolls a round on over: mitres of such runs were wrong without a word, by 0.02 to 0.2 of the radius. Asked of the mitred corners alone,
    // three of 3,344 random fillets are silent again, for two more right
    private const double LooseRun = 0.01;

    // ChFi3d takes an edge that turns by up to 0.1 radians for smooth
    private const double NearlySmooth = 0.15;

    /// <summary>
    /// The fillet with its corners of more than three edges mitred, but those with every edge rounded by one radius; null where there's no such corner, or where it can't be
    /// made so (the rounds there of different kinds, or the same round twice, or a run or the Boolean failed), and ChFi3d's own stands.
    /// </summary>
    /// <param name="shape">The shape filleted.</param>
    /// <param name="specs">Its edges and radii.</param>
    /// <param name="options">The fillet's options.</param>
    /// <param name="contours">ChFi3d with the contours of the specs given, not built.</param>
    /// <param name="whole">That of all of them.</param>
    /// <param name="check">The operation's checks of a result.</param>
    /// <param name="refused">Corners of three edges and two rounds to mitre as well, where ChFi3d's own is refused as wrong (decision 87306).</param>
    /// <param name="own">Given ChFi3d's own fillet and what it left, where that has the mitres itself and is right: it needn't be built again
    /// (decision 87308).</param>
    public static EngineOutcome? ManyEdgeMitres(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<EdgeFillet[], MakeFillet> contours, MakeFillet whole,
                                                Func<Shape, Diagnostic?> check, IReadOnlyList<Kerf.Topology.Vertex>? refused = null, Action<MakeFillet, EngineOutcome>? own = null)
    {
        int count = whole.ContourCount;
        if (count < 2)
        {
            return null;
        }
        var corners = whole.InternalBuilder().ContourCorners(refused is not null);
        bool Mitred((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends) c) =>
            (c.SharpEdges > 3 || (c.Ends.Count == 2 && refused?.Any(v => v.IsSame(c.Corner)) == true && whole.InternalBuilder().EdgesAlike(c.Corner)))
            && c.Ends.Count > 1 && c.Ends.Count <= c.SharpEdges && !AllByOneRadius(c) && c.Ends[0].Kind is TypeOfConcavity.Convex or TypeOfConcavity.Concave
            && c.Ends.TrueForAll(e => e.Kind == c.Ends[0].Kind) && c.Ends.DistinctBy(static e => e.Contour).Count() == c.Ends.Count;
        static bool AllByOneRadius((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends) c) =>
            c.Ends.Count == c.SharpEdges && c.Ends.TrueForAll(e => e.Radius == c.Ends[0].Radius);
        var mitred = corners.FindAll(Mitred);
        if (mitred.Count == 0)
        {
            return null;
        }

        // In the shape's own order, whatever the order asked, so that the same edges give the same result (decision 87309)
        var places = new Dictionary<Shape, int>(ShapeHasher.Instance);
        foreach (Edge edge in shape.AllEdges())
        {
            places.TryAdd(edge, places.Count);
        }
        int[] firsts = new int[count + 1];
        Array.Fill(firsts, int.MaxValue);
        foreach (EdgeFillet spec in specs)
        {
            int c = whole.InternalBuilder().Contains(spec.Edge);
            firsts[c] = Math.Min(firsts[c], places.GetValueOrDefault(spec.Edge, int.MaxValue));
        }
        (EdgeFillet[] asked, MakeFillet askedWhole) = (specs, whole);
        EdgeFillet[] inOrder = [.. specs.OrderBy(s => firsts[whole.InternalBuilder().Contains(s.Edge)])];
        if (!inOrder.SequenceEqual(specs) && contours(inOrder) is var again && again.ContourCount == count)
        {
            (specs, whole) = (inOrder, again);
            corners = whole.InternalBuilder().ContourCorners(refused is not null);
            mitred = corners.FindAll(Mitred);
        }
        bool? smoothBeside = null;
        var tried = new List<(Track[] Way, bool Fuzzy)>();
        long inVain = 0;
        // Whether one was found that held to every run, and one that is valid too and failed another check
        bool held = false, sliver = false;
        var ran = new Dictionary<string, (Track Track, List<Diagnostic> Warnings)?>();

        // The runs share most of the part's faces, and so do the checks of the Booleans between them
        using Kerf.Booleans.BooleanChecks.Scope checks = Kerf.Booleans.BooleanChecks.Use();
        try
        {
            if (refused is null && mitred.TrueForAll(static c => c.Ends.Count == 2) && WithoutPlates())
            {
                return null;
            }
            if (Mitre() is { } mitre)
            {
                return mitre;
            }
            if (ReferenceEquals(whole, askedWhole) || held)
            {
                return null;
            }
            // ChFi3d and the Boolean can fail in one order of the edges and not in another: once more in the order asked (decision 87313)
            (specs, whole) = (asked, askedWhole);
            corners = whole.InternalBuilder().ContourCorners(refused is not null);
            mitred = corners.FindAll(Mitred);
            return Mitre();
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || e is UndecidedPointException)
        {
            return null;
        }

        EngineOutcome? Mitre() => (mitred.Exists(InOneLine) && Runs(true, inOneLine: true) is { } fewer ? Made(fewer) : null)
            ?? ((Runs(true) ?? Runs(false)) is { } runs ? Made(runs) : null);

        // Now and then ChFi3d has the mitre itself (two rounds in one line across a tip, as a square pyramid's opposite edges): then its own
        // stands, for a tenth of the time. It is asked with its plates left out, so that where it needs one it says so at once
        bool WithoutPlates()
        {
            if (mitred.Exists(NeedsPlate))
            {
                return false;
            }
            MakeFillet trial = contours(specs);
            trial.InternalBuilder().StopAtPlates = true;
            EngineOutcome outcome = MakerOutcome.Of(trial, default, [shape]);
            if (!outcome.IsDone || trial.InternalBuilder().PatchesOffTheBall.Any(p => mitred.Exists(m => m.Corner.IsSame(p.Corner)))
                || Validity.Problem(outcome.Shape(), "The fillet") is not null || check(outcome.Shape()) is not null)
            {
                return false;
            }
            own?.Invoke(trial, outcome with { Valid = true });
            return true;
        }

        // Whether ChFi3d is sure to need a plate, from the edges alone (decision 87308). It has the mitre itself only where the two rounds'
        // contacts end in the same two points, one on each sharp edge between: four edges, the two rounded ones apart. Not sure, false,
        // where an edge isn't straight or a face not flat
        bool NeedsPlate((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends) corner)
        {
            if (corner.SharpEdges != 4 || corner.Ends is not [var a, var b])
            {
                return true;
            }
            var neighbours = new Neighbours(shape);
            if (ReadAngle(neighbours, a.Edge) is not { } one || ReadAngle(neighbours, b.Edge) is not { } two || !double.IsFinite(a.Radius) || !double.IsFinite(b.Radius))
            {
                return false;
            }
            foreach (Side side in new[] { one.One, one.Two })
            {
                foreach (Side other in new[] { two.One, two.Two })
                {
                    if (side.Face.IsSame(other.Face))
                    {
                        return true;
                    }
                    foreach (Edge between in neighbours.Edges(side.Face))
                    {
                        if (between.AllVertices().Any(v => v.IsSame(corner.Corner)) && neighbours.Edges(other.Face).Any(e => e.IsSame(between))
                            && ReadAngle(neighbours, between) is { } sharp)
                        {
                            // How far from the corner each round's contact meets this edge
                            double At(in Corner round, double radius) => radius * round.ContactPerRadius / Math.Max(1e-12, new Vector3D(round.Along).Cross(new Vector3D(sharp.Along)).Magnitude);
                            double first = At(one, a.Radius), second = At(two, b.Radius);
                            if (Math.Abs(first - second) > 1e-6 * Math.Max(1, Math.Max(first, second)))
                            {
                                return true;
                            }
                        }
                    }
                }
            }
            return false;
        }

        // Whether two of the rounds there are in one line across the tip, so that ChFi3d has their mitre itself in one run (decision 87312)
        bool InOneLine((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends) corner) =>
            corner.Ends.Exists(a => corner.Ends.Exists(b => a.Contour < b.Contour && Across(corner, a.Contour, b.Contour)));

        bool Across((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends) corner, int one, int two)
        {
            var pair = corner.Ends.FindAll(e => e.Contour == one || e.Contour == two);
            var neighbours = new Neighbours(shape);
            return corner.SharpEdges == 4 && pair.Count == 2 && pair.TrueForAll(e => double.IsFinite(e.Radius) && ReadAngle(neighbours, e.Edge) is not null)
                && !NeedsPlate((corner.Corner, corner.SharpEdges, pair));
        }

        // Which contours each run rounds, as runs in common for each run to fuse. No run has two that meet at a corner to mitre. A round
        // may be in several: what each run leaves holds all that's wanted, so in common they leave it where every corner has a run with all
        // its rounds. Rounds that meet at another corner need that where three or more meet, as they leave the ball's skin there, or a
        // convex and a concave; where two alike do, only if asked, as they meet in a mitre too
        List<List<bool[]>>? Runs(bool together, bool inOneLine = false)
        {
            var parts = new List<int[]>();
            var meets = new Dictionary<int, HashSet<int>>();
            int[] group = [.. Enumerable.Range(0, count + 1)];
            int Root(int c)
            {
                while (group[c] != c)
                {
                    c = group[c];
                }
                return c;
            }
            foreach (var corner in corners)
            {
                int[] ends = [.. corner.Ends.Select(static e => e.Contour).Distinct()];
                if (Mitred(corner))
                {
                    foreach (int end in ends)
                    {
                        (meets.TryGetValue(end, out var others) ? others : meets[end] = []).UnionWith(ends.Where(e => e != end && !(inOneLine && Across(corner, end, e))));
                    }
                }
                else if (ends.Length > 1 && (together || ends.Length > 2 || corner.Ends.Exists(e => e.Kind != corner.Ends[0].Kind)))
                {
                    parts.Add(ends);
                    foreach (int end in ends)
                    {
                        group[Root(end)] = Root(ends[0]);
                    }
                }
            }
            if (parts.Exists(p => p.Any(c => meets.TryGetValue(c, out var others) && p.Any(others.Contains))))
            {
                return null; // the same two rounds meet at a corner to mitre and at one that needs them both
            }

            // Those joined to a corner to mitre are shared out; the rest are in every run. Of one kind each group, as what's in common, or in
            // either, would undo the other kind
            var shared = new Dictionary<int, bool>();
            foreach (var corner in mitred)
            {
                bool kind = corner.Ends[0].Kind == TypeOfConcavity.Concave;
                foreach (var end in corner.Ends)
                {
                    if (!shared.TryAdd(Root(end.Contour), kind) && shared[Root(end.Contour)] != kind)
                    {
                        return null;
                    }
                }
            }
            if (corners.Exists(c => c.Ends.Exists(e => shared.TryGetValue(Root(e.Contour), out bool kind) && e.Kind != (kind ? TypeOfConcavity.Concave : TypeOfConcavity.Convex))))
            {
                return null;
            }

            // Each part goes in the first run it can, one after another as they meet, which gives a loop of an even number two runs
            List<HashSet<int>> Shared(bool kind)
            {
                var runs = new List<HashSet<int>>();
                var placed = new HashSet<int>();
                for (int start = 1; start <= count; start++)
                {
                    if (!shared.TryGetValue(Root(start), out bool own) || own != kind)
                    {
                        continue;
                    }
                    var queue = new Queue<int>([start]);
                    while (queue.TryDequeue(out int at))
                    {
                        if (!placed.Add(at))
                        {
                            continue;
                        }
                        foreach (int[] part in parts.Where(p => p.Contains(at)).DefaultIfEmpty([at]))
                        {
                            if (!runs.Exists(r => r.IsSupersetOf(part)))
                            {
                                HashSet<int>? free = runs.Find(r => !part.Any(c => meets.TryGetValue(c, out var others) && others.Overlaps(r)));
                                if (free is null)
                                {
                                    runs.Add(free = []);
                                }
                                free.UnionWith(part);
                            }
                            Array.ForEach(part, queue.Enqueue);
                        }
                        if (meets.TryGetValue(at, out var beside))
                        {
                            foreach (int next in beside)
                            {
                                queue.Enqueue(next);
                            }
                        }
                    }
                }
                return runs is [] ? [[]] : runs;
            }
            List<HashSet<int>> cuts = Shared(false), adds = Shared(true);
            return cuts.Count * adds.Count > MostMitreRuns ? null
                : [.. adds.Select(add => (List<bool[]>)[.. cuts.Select(cut =>
                    (bool[])[.. Enumerable.Range(0, count + 1).Select(c => c > 0 && (!shared.TryGetValue(Root(c), out bool kind) || (kind ? add : cut).Contains(c)))])])];
        }

        EngineOutcome? Made(List<List<bool[]>> runs)
        {
            var warnings = new List<Diagnostic>();
            var parts = new List<Track>();
            double tolerance = Math.Min(1e-3 * specs.Min(static s => Math.Min(s.Radius, s.EndRadius ?? s.Radius)), 1e-5);
            foreach (List<bool[]> common in runs)
            {
                var singles = new List<Track>();
                foreach (bool[] taken in common)
                {
                    Cancellation.ThrowIfRequested();
                    if (Once([.. specs.Where(s => ContourOf(s) is > 0 and var c && taken[c])]) is not var (run, said))
                    {
                        return null;
                    }
                    warnings.AddRange(said.FindAll(d => !warnings.Exists(w => w.Message == d.Message)));
                    singles.Add(run);
                }
                if (runs.Count == 1)
                {
                    return Together(singles, common: true, tolerance).Select(Finished).FirstOrDefault(static o => o is not null);
                }
                if (Together(singles, common: true, tolerance).FirstOrDefault() is not { } part)
                {
                    return null;
                }
                parts.Add(part);
            }
            return Together(parts, common: false, tolerance).Select(Finished).FirstOrDefault(static o => o is not null);

            EngineOutcome? Finished(Track together)
            {
                Track result = together.Joined();
                Shape made = result.Shape;
                if (made.AllSolids().Length != Math.Max(1, shape.AllSolids().Length) || Validity.Problem(made, "The fillet") is not null)
                {
                    return null;
                }
                // Asked again of the finished fillet, where it would refuse it in the place of the patch
                if (check(made) is not null || KeptTwice(shape, made, specs.Select(static s => s.Edge)) is not null)
                {
                    sliver = true;
                    return null;
                }
                Interlocked.Increment(ref s_manyEdgeMitres);
                return new EngineOutcome(true, () => made, result.History(), Valid: true, Warnings: [.. warnings]);
            }
        }

        int ContourOf(EdgeFillet spec) => whole.InternalBuilder().Contains(spec.Edge);

        // Each run is made once, whatever it is asked for
        (Track Track, List<Diagnostic> Warnings)? Once(EdgeFillet[] own)
        {
            string key = string.Join(' ', own.Select(s => Array.IndexOf(asked, s)));
            if (!ran.TryGetValue(key, out var run))
            {
                var said = new List<Diagnostic>();
                ran[key] = run = Run(own, said) is { } track ? (track, said) : null;
            }
            return run;
        }

        // What all of them hold (or, not common, what any does), one after another, and seen to be so against each of them (decision 87309): a
        // Boolean can lose a crossing without a word, and then a round is gone. In the order given and in the other: each that does, for the
        // caller to take the first that passes the other checks. No way is tried twice, and past the most work in vain none is begun but
        // the first two, so that the patch isn't waited for (decision 87313)
        IEnumerable<Track> Together(List<Track> tracks, bool common, double tolerance)
        {
            if (tracks.Count == 1)
            {
                yield return tracks[0];
                yield break;
            }
            foreach (bool reversed in new[] { false, true })
            {
                // Two faces that nearly run together leave a sliver between them, valid and refused by the checks: the other order leaves it too, a
                // fuzzy tolerance doesn't
                Track[] way = reversed && !sliver ? [.. Enumerable.Reverse(tracks)] : [.. tracks];
                if (tried.Exists(t => t.Fuzzy == sliver && t.Way.SequenceEqual(way, ReferenceEqualityComparer.Instance)) || (tried.Count > 1 && inVain > MostWorkInVain))
                {
                    continue;
                }
                tried.Add((way, sliver));
                Track? all = null;
                try
                {
                    all = Way(way, tracks, common, tolerance);
                }
                // One that fails, or has a point nothing can decide, leaves the next way to try
                catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || e is UndecidedPointException)
                {
                }
                if (all is not null)
                {
                    held = true;
                    yield return all;
                }
            }
        }

        Track? Way(Track[] way, List<Track> tracks, bool common, double tolerance)
        {
            Track all = way[0];
            long work = 0;
            foreach (Track track in way[1..])
            {
                Cancellation.ThrowIfRequested();
                if (all.With(track, common, sliver, ref work) is not { } both)
                {
                    return null;
                }
                all = both;
            }
            if (HoldsToEach(all, tracks, common, tolerance))
            {
                return all;
            }
            inVain += work;
            return null;
        }

        bool SmoothBeside()
        {
            var neighbours = new Neighbours(shape);
            var ends = new HashSet<Shape>(specs.SelectMany(static s => s.Edge.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
            return shape.AllEdges().Any(e => e.AllVertices().Any(v => ends.Contains(v))
                && neighbours.Faces(e) is [var one, var two] && Kerf.Engine.Fillets.ChFi3d.IsTangentFacesWithin(e, one, two, NearlySmooth));
        }

        // One run of ChFi3d, unless it is one of those whose result another construction takes the place of
        Track? Run(EdgeFillet[] own, List<Diagnostic> warnings)
        {
            if (own.Length == 0)
            {
                return new Track(shape, shape, static s => [s], static _ => []);
            }
            MakeFillet fillet = contours(own);
            EngineOutcome outcome = MakerOutcome.Of(fillet, default, [shape]);
            if (!outcome.IsDone || outcome.History is not { } history)
            {
                return null;
            }
            // A round alone can end in a patch off the ball too, now and then: a mitre with it would be as wrong as the patch it replaces
            if (fillet.InternalBuilder().PatchesOffTheBall.Any(p => mitred.Exists(m => m.Corner.IsSame(p.Corner))))
            {
                return null;
            }
            Shape made = outcome.Shape();

            List<Shape> faces = [];
            for (int i = 1; i <= fillet.SurfaceCount; i++)
            {
                faces.AddRange(fillet.NewFaces(i));
            }
            if (OffRound(shape, own, options, faces) || LostBeside(shape, own, options, f => fillet.IsDeleted(f), made, out _)
                || InsteadOfAlgorithm(shape, own, options, fillet, outcome.Shape) is not null
                || PivotsInstead(shape, own, options, static (_, _) => Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(FilletDiagnostics.Failed, "")), out Diagnostic? pivots) is not null
                || pivots is not null)
            {
                return null;
            }
            foreach (Diagnostic warning in FilletOperations.Creased(fillet, outcome.Shape).Concat(PatchedCorners.Warnings(fillet, own)))
            {
                if (!warnings.Exists(w => w.Message == warning.Message))
                {
                    warnings.Add(warning);
                }
            }
            double tolerance = Math.Max(Tool.MaxTolerance(made, ShapeKind.Edge), Tool.MaxTolerance(made, ShapeKind.Vertex));
            double least = own.Min(static s => Math.Min(s.Radius, s.EndRadius ?? s.Radius));
            if (tolerance > least)
            {
                return null;
            }
            if (tolerance > LooseRun * least && (smoothBeside ??= SmoothBeside()))
            {
                return null;
            }
            return new Track(shape, made, s => history.IsRemoved(s) ? [] : history.Modified(s) is { Count: > 0 } now ? now : [s], s => history.Generated(s));
        }
    }

    // Whether the shape is what all of these hold in common (or, not common, what any holds), by points of its faces, edges and corners and
    // of theirs: each of its own is in every one of them (or outside every one) or on it, and each of theirs that is so is on it. Only
    // on faces that aren't the same in all of them, so that the cost is the rounds', not the part's
    private static bool HoldsToEach(Track all, List<Track> tracks, bool common, double tolerance)
    {
        var context = new Kerf.Engine.Intersection.Tools.IntersectionContext();
        var same = new HashSet<Shape>(ShapeHasher.Instance);
        var sameThere = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Face face in tracks[0].From.AllFaces())
        {
            if (tracks.TrueForAll(t => t.Now(face) is [var now] && now.IsSame(tracks[0].Now(face)[0])))
            {
                same.Add(tracks[0].Now(face)[0]);
                IReadOnlyList<Shape> now = all.Now(face);
                if (now.Count == 0)
                {
                    return false; // a face that every one of them has, gone
                }
                sameThere.UnionWith(now);
            }
        }
        SolidClassifier[] each = [.. tracks.Select(static t => new SolidClassifier(t.Shape))];
        var whole = new SolidClassifier(all.Shape);
        var boxes = new Dictionary<Shape, (Face Face, BoundingBox Box)[]>(ShapeHasher.Instance);
        Containment wrong = common ? Containment.Out : Containment.In;
        foreach (Point3D p in Points(all.Shape, sameThere))
        {
            bool on = false;
            for (int i = 0; i < each.Length; i++)
            {
                each[i].Perform(p, tolerance);
                if (each[i].State() == wrong && Away(p, tracks[i].Shape))
                {
                    return false;
                }
                on |= each[i].State() == Containment.On;
            }
            if (!on && !tracks.Exists(t => !Away(p, t.Shape)))
            {
                return false;
            }
        }
        for (int i = 0; i < tracks.Count; i++)
        {
            foreach (Point3D p in Points(tracks[i].Shape, same))
            {
                bool shared = true;
                for (int j = 0; j < each.Length && shared; j++)
                {
                    if (j != i)
                    {
                        each[j].Perform(p, tolerance);
                        shared = each[j].State() != wrong;
                    }
                }
                if (!shared)
                {
                    continue;
                }
                whole.Perform(p, tolerance);
                if (whole.State() != Containment.On && Away(p, all.Shape)
                    // On another's boundary to within the tolerance, it may be just the wrong side of it
                    && Enumerable.Range(0, each.Length).All(j => j == i || Strictly(each[j], p, tracks[j].Shape)))
                {
                    return false;
                }
            }
        }
        return true;

        bool Strictly(SolidClassifier classifier, in Point3D p, Shape shape)
        {
            classifier.Perform(p, tolerance);
            return classifier.State() is not Containment.On && Away(p, shape);
        }

        // The classifier shoots a line, so a point on a face it runs nearly along may be told in or out: measured before it is held against it
        bool Away(in Point3D p, Shape shape)
        {
            if (!boxes.TryGetValue(shape, out (Face Face, BoundingBox Box)[]? faces))
            {
                boxes[shape] = faces = [.. shape.AllFaces().Select(f => (f, f.BoundsOrThrow(optimal: false).Enlarged(2 * tolerance)))];
            }
            foreach ((Face face, BoundingBox box) in faces)
            {
                if (box.Contains(p) && Kerf.Measurement.MeasureOperations.Distance(face, new MakeVertex(p).Vertex()).TryGetValue(out var off) && off.Value <= 2 * tolerance)
                {
                    return false;
                }
            }
            return true;
        }

        IEnumerable<Point3D> Points(Shape shape, HashSet<Shape> except)
        {
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (Face face in shape.AllFaces())
            {
                if (except.Contains(face))
                {
                    continue;
                }
                Point3D inside = default;
                Point2D uv = default;
                if (AlgoTools3D.PointInFace(face, ref inside, ref uv, context) == 0)
                {
                    yield return inside;
                }
                foreach (Edge edge in face.AllEdges())
                {
                    if (Tool.Degenerated(edge) || !seen.Add(edge))
                    {
                        continue;
                    }
                    var curve = new EdgeCurveAdaptor(edge);
                    double first = curve.FirstParameter(), last = curve.LastParameter();
                    foreach (double share in new[] { 0.0, 0.17, 0.39, 0.61, 0.83, 1.0 })
                    {
                        yield return curve.Value(first + share * (last - first));
                    }
                }
            }
        }
    }

    /// <summary>A shape made from another, with what became of the other's faces, edges and vertices and what they made.</summary>
    private sealed record Track(Shape From, Shape Shape, Func<Shape, IReadOnlyList<Shape>> Now, Func<Shape, IReadOnlyList<Shape>> Made)
    {
        /// <summary>The two combined: what became of a sub-shape is what the Boolean left of what each had of it. Made again with a fuzzy tolerance, as the
        /// public Boolean's is, where it failed or lost an edge where faces cross, or from the start where asked; null where that did too.</summary>
        public Track? With(Track other, bool common, bool fuzzily, ref long work)
        {
            double loose = 10 * Math.Max(Tool.MaxTolerance(Shape, ShapeKind.Edge), Tool.MaxTolerance(other.Shape, ShapeKind.Edge));
            foreach (double fuzzy in fuzzily ? new[] { loose } : [0, loose])
            {
                work += (long)Shape.AllFaces().Count() * other.Shape.AllFaces().Count();
                Kerf.Engine.Booleans.Api.BooleanOperation operation = common ? new Kerf.Engine.Booleans.Api.Common() : new Kerf.Engine.Booleans.Api.Fuse();
                operation.SetFuzzyValue(fuzzy);
                if (Boolean(operation, Shape, [other.Shape], out History? history, parallel: true) is { } both && history is not null
                    && Kerf.Booleans.SectionEdgesLost.Find(operation, operation.InternalShape(), fuzzy, out _) is not { Severity: Severity.Error })
                {
                    HashSet<Shape> inBoth = SubShapes(both);
                    return new Track(From, both, s => Left(Now(s).Concat(other.Now(s)), inBoth, history), s => Left(Made(s).Concat(other.Made(s)), inBoth, history));
                }
            }
            return null;
        }

        // What a step that made a shape of these sub-shapes left of what each was
        private static IReadOnlyList<Shape> Left(IEnumerable<Shape> before, HashSet<Shape> inMade, History history)
        {
            var left = new List<Shape>();
            foreach (Shape s in before)
            {
                foreach (Shape now in history.IsRemoved(s) ? [] : history.Modified(s) is { Count: > 0 } changed ? changed : [s])
                {
                    if (inMade.Contains(now) && !left.Exists(l => l.IsSame(now)))
                    {
                        left.Add(now);
                    }
                }
            }
            return left;
        }

        private static HashSet<Shape> SubShapes(Shape shape)
        {
            var all = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (ShapeKind kind in new[] { ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex })
            {
                for (Explorer e = new(shape, kind); e.More(); e.Next())
                {
                    all.Add(e.Current());
                }
            }
            return all;
        }

        /// <summary>
        /// The same with each face in one piece again. A round that ends on a face carried on past its own edge has that face larger than the
        /// other runs have it, and the Boolean splits it where they differ: such an edge, between two pieces of one face, goes.
        /// </summary>
        public Track Joined()
        {
            var within = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (Face face in From.AllFaces())
            {
                if (Now(face) is { Count: > 1 } pieces)
                {
                    var seen = new HashSet<Shape>(ShapeHasher.Instance);
                    foreach (Shape piece in pieces)
                    {
                        within.UnionWith(piece.AllEdges().Select(static e => (Shape)e).Distinct(ShapeHasher.Instance).ToList().FindAll(e => !seen.Add(e)));
                    }
                }
            }
            if (within.Count == 0)
            {
                return this;
            }
            var join = new UnifySameDomain(Shape, unifyEdges: false, unifyFaces: true);
            foreach (Edge edge in Shape.AllEdges())
            {
                if (!within.Contains(edge))
                {
                    join.KeepShape(edge);
                }
            }
            join.Build();
            Shape joined = join.Shape();
            HashSet<Shape> inJoined = SubShapes(joined);
            History history = join.History()!;
            return new Track(From, joined, s => Left(Now(s), inJoined, history), s => Left(Made(s), inJoined, history));
        }

        /// <summary>The whole as a history from the shape filleted.</summary>
        public History History()
        {
            var history = new History();
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (ShapeKind kind in new[] { ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex })
            {
                for (Explorer e = new(From, kind); e.More(); e.Next())
                {
                    Shape s = e.Current();
                    if (!seen.Add(s))
                    {
                        continue;
                    }
                    IReadOnlyList<Shape> now = Now(s);
                    if (now.Count == 0)
                    {
                        history.Remove(s);
                    }
                    foreach (Shape image in now)
                    {
                        if (!image.IsSame(s))
                        {
                            history.AddModified(s, image);
                        }
                    }
                    foreach (Shape made in Made(s))
                    {
                        history.AddGenerated(s, made);
                    }
                }
            }
            return history;
        }
    }
}
