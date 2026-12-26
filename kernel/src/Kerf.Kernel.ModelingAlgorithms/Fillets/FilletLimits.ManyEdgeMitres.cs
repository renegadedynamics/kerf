// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

/// <summary>
/// Two rounds that meet at a corner of four edges or more, the others left sharp (lane MEC; decision 87302). Such a corner is the
/// mitre, as at three edges: each round goes on as if it were alone, and the solid keeps what both leave (or, between concave edges, what
/// either adds). OCCT fills it with a plate instead. ChFi3d ends one round alone rightly there, across as many faces as
/// it meets, so the rounds are shared out between runs of ChFi3d in which no two meet at such a corner, and the runs' results are put in common
/// (or fused). One Boolean finds the mitre and where it ends, on any of the faces between, for faces and radii of any kind.
/// </summary>
internal static partial class FilletLimits
{
    // Counted for the tests: fillets made this way
    internal static long s_manyEdgeMitres;

    // More runs than this and ChFi3d's own fillet stands: a round loop through corners takes two, or three where they're odd in number
    private const int MostMitreRuns = 6;

    /// <summary>
    /// The fillet with its corners of two rounds and more than three edges mitred; null where there's no such corner, or where it can't be
    /// made so (the rounds there of different kinds, or the same round twice, or a run or the Boolean failed), and ChFi3d's own stands.
    /// </summary>
    /// <param name="shape">The shape filleted.</param>
    /// <param name="specs">Its edges and radii.</param>
    /// <param name="options">The fillet's options.</param>
    /// <param name="contours">ChFi3d with the contours of the specs given, not built.</param>
    /// <param name="whole">That of all of them.</param>
    /// <param name="check">The operation's checks of a result.</param>
    public static EngineOutcome? ManyEdgeMitres(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<EdgeFillet[], MakeFillet> contours, MakeFillet whole,
                                                Func<Shape, Diagnostic?> check)
    {
        int count = whole.ContourCount;
        if (count < 2)
        {
            return null;
        }
        var corners = whole.InternalBuilder().ContourCorners();
        static bool Mitred((Kerf.Topology.Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind)> Ends) c) =>
            c.SharpEdges > 3 && c.Ends is [var a, var b] && a.Contour != b.Contour && a.Kind == b.Kind && a.Kind is TypeOfConcavity.Convex or TypeOfConcavity.Concave;
        var mitred = corners.FindAll(Mitred);
        if (mitred.Count == 0)
        {
            return null;
        }
        try
        {
            return !WithoutPlates() && (Runs(true) ?? Runs(false)) is { } runs ? Made(runs) : null;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }

        // Now and then ChFi3d has the mitre itself (two rounds in one line across a tip, as a square pyramid's opposite edges): then its own
        // stands, for a tenth of the time. It is asked with its plates left out, so that where it needs one it says so at once
        bool WithoutPlates()
        {
            MakeFillet trial = contours(specs);
            trial.InternalBuilder().StopAtPlates = true;
            EngineOutcome outcome = MakerOutcome.Of(trial, default, [shape]);
            return outcome.IsDone && !trial.InternalBuilder().PatchesOffTheBall.Any(p => mitred.Exists(m => m.Corner.IsSame(p.Corner)))
                && Validity.Problem(outcome.Shape(), "The fillet") is null && check(outcome.Shape()) is null;
        }

        // Which contours each run rounds, as runs in common for each run to fuse. Contours that meet at another corner go together: where
        // three rounds or more meet, or a convex and a concave, always; where two alike do, only if asked, as they meet in a mitre too
        List<List<bool[]>>? Runs(bool together)
        {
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
                if (!Mitred(corner) && corner.Ends.Count > 1
                    && (together || corner.Ends.Count > 2 || corner.Ends[0].Kind != corner.Ends[1].Kind || corner.Ends[0].Contour == corner.Ends[1].Contour))
                {
                    foreach (var end in corner.Ends)
                    {
                        group[Root(end.Contour)] = Root(corner.Ends[0].Contour);
                    }
                }
            }

            // Those that meet at a corner to mitre go in different runs: coloured, each with the first colour free
            var apart = new Dictionary<int, HashSet<int>>();
            var concave = new Dictionary<int, bool>();
            foreach (var corner in mitred)
            {
                int a = Root(corner.Ends[0].Contour), b = Root(corner.Ends[1].Contour);
                bool kind = corner.Ends[0].Kind == TypeOfConcavity.Concave;
                if (a == b || (concave.TryGetValue(a, out bool was) && was != kind) || (concave.TryGetValue(b, out was) && was != kind))
                {
                    return null;
                }
                concave[a] = concave[b] = kind;
                (apart.TryGetValue(a, out var beside) ? beside : apart[a] = []).Add(b);
                (apart.TryGetValue(b, out beside) ? beside : apart[b] = []).Add(a);
            }

            // Rounds of both kinds in one group, one of whose corners is mitred: what's in common, or in either, would undo one kind
            foreach (var corner in corners)
            {
                foreach (var end in corner.Ends)
                {
                    if (concave.TryGetValue(Root(end.Contour), out bool kind) && end.Kind != (kind ? TypeOfConcavity.Concave : TypeOfConcavity.Convex))
                    {
                        return null;
                    }
                }
            }
            var colour = new Dictionary<int, int>();
            foreach (int start in apart.Keys)
            {
                var queue = new Queue<int>([start]);
                while (queue.TryDequeue(out int at))
                {
                    if (colour.ContainsKey(at))
                    {
                        continue;
                    }
                    int free = 0;
                    while (apart[at].Any(o => colour.TryGetValue(o, out int c) && c == free))
                    {
                        free++;
                    }
                    colour[at] = free;
                    foreach (int next in apart[at])
                    {
                        queue.Enqueue(next);
                    }
                }
            }
            int Colours(bool kind) => colour.Where(c => concave[c.Key] == kind).Select(static c => c.Value + 1).DefaultIfEmpty(1).Max();
            int cuts = Colours(false), adds = Colours(true);
            if (cuts * adds > MostMitreRuns)
            {
                return null;
            }

            // A contour with no such corner is in every run, and so in what they have in common and in what either has
            var runs = new List<List<bool[]>>();
            for (int add = 0; add < adds; add++)
            {
                var common = new List<bool[]>();
                for (int cut = 0; cut < cuts; cut++)
                {
                    common.Add([.. Enumerable.Range(0, count + 1).Select(c => c > 0
                        && (!colour.TryGetValue(Root(c), out int own) || own == (concave[Root(c)] ? add : cut)))]);
                }
                runs.Add(common);
            }
            return runs;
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
            Shape made = result!.Shape;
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
            var inBoth = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (ShapeKind kind in new[] { ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex })
            {
                for (Explorer e = new(both, kind); e.More(); e.Next())
                {
                    inBoth.Add(e.Current());
                }
            }
            IReadOnlyList<Shape> Left(IReadOnlyList<Shape> first, IReadOnlyList<Shape> second)
            {
                var left = new List<Shape>();
                foreach (Shape s in first.Concat(second))
                {
                    foreach (Shape now in history.IsRemoved(s) ? [] : history.Modified(s) is { Count: > 0 } changed ? changed : [s])
                    {
                        if (inBoth.Contains(now) && !left.Exists(l => l.IsSame(now)))
                        {
                            left.Add(now);
                        }
                    }
                }
                return left;
            }
            return new Track(From, both, s => Left(Now(s), other.Now(s)), s => Left(Made(s), other.Made(s)));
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
