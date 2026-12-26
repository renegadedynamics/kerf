// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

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

    // More runs than this and ChFi3d's own fillet stands: a corner takes as many as it has rounds, a loop through corners two or three
    private const int MostMitreRuns = 12;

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
            (c.SharpEdges > 3 || (c.Ends.Count == 2 && refused?.Any(v => v.IsSame(c.Corner)) == true)) && c.Ends.Count > 1 && c.Ends.Count <= c.SharpEdges && !AllByOneRadius(c) && c.Ends[0].Kind is TypeOfConcavity.Convex or TypeOfConcavity.Concave
            && c.Ends.TrueForAll(e => e.Kind == c.Ends[0].Kind) && c.Ends.DistinctBy(static e => e.Contour).Count() == c.Ends.Count;
        static bool AllByOneRadius((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends) c) =>
            c.Ends.Count == c.SharpEdges && c.Ends.TrueForAll(e => e.Radius == c.Ends[0].Radius);
        var mitred = corners.FindAll(Mitred);
        if (mitred.Count == 0)
        {
            return null;
        }
        try
        {
            return !(refused is null && mitred.TrueForAll(static c => c.Ends.Count == 2) && WithoutPlates()) && (Runs(true) ?? Runs(false)) is { } runs ? Made(runs) : null;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }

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

        // Which contours each run rounds, as runs in common for each run to fuse. No run has two that meet at a corner to mitre. A round
        // may be in several: what each run leaves holds all that's wanted, so in common they leave it where every corner has a run with all
        // its rounds. Rounds that meet at another corner need that where three or more meet, as they leave the ball's skin there, or a
        // convex and a concave; where two alike do, only if asked, as they meet in a mitre too
        List<List<bool[]>>? Runs(bool together)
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
                        (meets.TryGetValue(end, out var others) ? others : meets[end] = []).UnionWith(ends.Where(e => e != end));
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
            Track? result = null;
            foreach (List<bool[]> common in runs)
            {
                Track? part = null;
                foreach (bool[] taken in common)
                {
                    Cancellation.ThrowIfRequested();
                    EdgeFillet[] own = [.. specs.Where(s => whole.InternalBuilder().Contains(s.Edge) is var c && c > 0 && taken[c])];
                    if (Run(own, warnings) is not { } run)
                    {
                        return null;
                    }
                    part = part is null ? run : part.With(run, new EngineCommon());
                    if (part is null)
                    {
                        return null;
                    }
                }
                result = result is null ? part : result.With(part!, new EngineFuse());
                if (result is null)
                {
                    return null;
                }
            }
            result = result!.Joined();
            Shape made = result.Shape;
            if (made.AllSolids().Length != Math.Max(1, shape.AllSolids().Length) || Validity.Problem(made, "The fillet") is not null || check(made) is not null)
            {
                return null;
            }
            Interlocked.Increment(ref s_manyEdgeMitres);
            return new EngineOutcome(true, () => made, result.History(), Valid: true, Warnings: [.. warnings]);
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
            return new Track(shape, made, s => history.IsRemoved(s) ? [] : history.Modified(s) is { Count: > 0 } now ? now : [s], s => history.Generated(s));
        }
    }

    /// <summary>A shape made from another, with what became of the other's faces, edges and vertices and what they made.</summary>
    private sealed record Track(Shape From, Shape Shape, Func<Shape, IReadOnlyList<Shape>> Now, Func<Shape, IReadOnlyList<Shape>> Made)
    {
        /// <summary>The two combined: what became of a sub-shape is what the Boolean left of what each had of it.</summary>
        public Track? With(Track other, Kerf.Engine.Booleans.Api.BooleanOperation operation)
        {
            if (Boolean(operation, Shape, [other.Shape], out History? history) is not { } both || history is null)
            {
                return null;
            }
            HashSet<Shape> inBoth = SubShapes(both);
            return new Track(From, both, s => Left(Now(s).Concat(other.Now(s)), inBoth, history), s => Left(Made(s).Concat(other.Made(s)), inBoth, history));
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
