// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

// Some of a solid's faces moved along their normals, the faces beside them following (lane SC2, decision 3599)
public static partial class OffsetOperations
{
    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>
        /// The shape with <paramref name="faces"/> (its own, all on one of its solids) moved by <paramref name="distance"/> along their normals, out of the
        /// material when positive, into it when negative; the faces beside them extended or trimmed along their own surfaces to
        /// meet them, and the rest where they were. Where the solid keeps its faces and edges, those the move doesn't reach are its own,
        /// not made again. A flat face moved exactly level with the next that looks the same way becomes one with it. A round beside a moved face (a cylinder, torus or sphere tangent to it and to
        /// one other face) keeps its radius: it's taken off, the faces moved, and the edge left rounded again. A face that meets a
        /// moved one tangentially and isn't such a round is refused, as is a result that isn't one valid solid, a moved face that
        /// isn't at <paramref name="distance"/> from where it was, a volume the moved faces' areas don't account for, or a round
        /// the fillet can't put back; each says which. A round past one face's end, or both, is put back as
        /// the fillet builds it there, with the fillet's warning, <c>fillet.past-face-end</c>. Faces that then
        /// cross or touch one they didn't before, or another of the shape's solids, are refused with
        /// <see cref="OffsetDiagnostics.FacesMeet"/> (a pocket's floor moved through the bottom makes no hole), with how far they can
        /// move as its <see cref="DiagnosticValue.Limit"/> where that is proved; where it can't be decided, the result carries the
        /// warning <see cref="OffsetDiagnostics.Unverified"/>. Every face moves the same distance. The shape's other solids, where it has several,
        /// are kept as they are, and faces on more than one of them are refused.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
        /// <exception cref="ArgumentException">The shape has no solid, no face is given, or a face isn't the shape's own.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="distance"/> is zero or not finite.</exception>
        public Result<ShapeWithHistory<Shape>> OffsetFaces(IEnumerable<Face> faces, double distance, IProgress<double>? progress = null,
                                                           CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(faces);
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            NonZero(distance, nameof(distance));
            Solid[] solids = [.. s.AllSolids()];
            if (solids.Length == 0)
            {
                throw new KernelArgumentException($"Faces are offset on a solid, and the shape (a {s.Type}) has none.", nameof(shape));
            }
            Face[] own = [.. s.AllFaces()];
            var moved = new List<Face>();
            foreach (Face face in faces)
            {
                if (!own.Any(o => o.IsSame(face)))
                {
                    throw new KernelArgumentException("A face to offset isn't one of the shape's own.", nameof(faces));
                }
                if (!moved.Any(m => m.IsSame(face)))
                {
                    moved.Add(face);
                }
            }
            if (moved.Count == 0)
            {
                throw new KernelArgumentException("Give at least one face to offset.", nameof(faces));
            }
            if (solids.Length == 1)
            {
                return FacesMoved(s, solids[0], [.. moved], distance, progress, cancellationToken);
            }

            // A shape of several solids: the one the faces are on moved, the others kept
            Solid[] holding = [.. solids.Where(o => moved.Any(f => o.AllFaces().Any(g => g.IsSame(f))))];
            if (holding.Length != 1)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([FacesRefused(distance, $"the faces are on {holding.Length} of the shape's solids; move the faces of one "
                                                                                       + "solid at a time", moved.Select(static f => (Shape)f))]);
            }
            Result<ShapeWithHistory<Shape>> one = FacesMoved(s, holding[0], [.. moved], distance, progress, cancellationToken);
            if (!one.TryGetValue(out ShapeWithHistory<Shape>? done))
            {
                return one;
            }
            var builder = new BrepBuilder();
            var compound = new Compound();
            builder.MakeCompound(ref compound);
            builder.Add(compound, done.Shape);
            foreach (Solid kept in solids.Where(o => !o.IsSame(holding[0])))
            {
                builder.Add(compound, kept);
            }
            Shape together = compound;
            History history = done.History.ToEngine();
            // The moved solid's warnings carried, as on one solid (review 2's R1: a round put back past a face's end, decision 3183)
            System.Collections.Immutable.ImmutableArray<Diagnostic> warned = [.. one.Diagnostics.Where(static d => !d.IsError).Distinct()];
            return EngineOperation.Run<Shape>(_ => new EngineOutcome(true, () => together, history, Valid: true, Warnings: warned),
                                              FacesRefused(distance, "the offset failed", moved.Select(static f => (Shape)f)), progress, cancellationToken);
        }
    }

    private const string FacesWhat = "The faces' offset";

    private static readonly MassOptions FacesPrecise = new() { Tolerance = 1e-10 };

    private static readonly MassOptions AreaPrecise = new() { Tolerance = 1e-7 };

    // A round beside a moved face: its radius and the faces it's tangent to, the moved one first
    private sealed record FaceRound(Face Face, double Radius, Face One, Face Two);

    private static Diagnostic FacesRefused(double distance, string why, IEnumerable<Shape> shapes) =>
        Diagnostic.Error(OffsetDiagnostics.Failed, $"The faces couldn't be offset by {distance:G6}: {why}.").WithShapes(shapes);

    // What was made, unless it now meets itself or another solid of the shape (decision 3737): then why not
    private static Result<ShapeWithHistory<Shape>> MeetingNothing(Shape input, Solid moving, Face[] moved, double distance, Result<ShapeWithHistory<Shape>> made,
                                                                  WorkBudget budget, CancellationToken cancellationToken)
    {
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? done))
        {
            return made;
        }
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        using InexactFits.Scope fits = InexactFits.Watch();
        Diagnostic? problem;
        try
        {
            problem = MovedFacesMeet.Problem(input, moving, moved, distance, done.Shape, done.History, cancellationToken);
            // How far the faces can go is said only where it is found so too: a thousandth under it they move, and just past it not
            if (problem?.Values.FirstOrDefault(static v => v.Name == DiagnosticValue.Limit) is { Value: > 0 and var limit }
                && !(Moves(limit * 0.999) && !Moves(limit * 1.0001)))
            {
                problem = MovedFacesMeet.Problem(input, moving, moved, distance, done.Shape, done.History, cancellationToken, limits: false);
            }
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            problem = Diagnostic.Warning(OffsetDiagnostics.Unverified, "The faces' offset couldn't be checked for whether it passes through itself: the check failed.")
                                .WithShapes(moved.Select(static f => (Shape)f));
        }
        return problem switch
        {
            null => made,
            { IsError: true } refused => Result<ShapeWithHistory<Shape>>.Failure([refused]),
            var warning => Result<ShapeWithHistory<Shape>>.Success(done, [.. made.Diagnostics, warning]),
        };

        bool Moves(double size)
        {
            double by = Math.CopySign(size, distance);
            return FacesOffset(moving, moved, by, anew: false, [], budget, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? tried)
                   && MovedFacesMeet.Problem(input, moving, moved, by, tried.Shape, tried.History, cancellationToken, limits: false) is not { IsError: true };
        }
    }

    // The faces of a solid moved, and what it then meets looked for. Where a solid that kept its faces and edges doesn't pass, or its rounds
    // don't go back, every face is made again
    private static Result<ShapeWithHistory<Shape>> FacesMoved(Shape input, Solid moving, Face[] moved, double distance, IProgress<double>? progress,
                                                             CancellationToken cancellationToken)
    {
        var taken = new List<MoveWay>();
        var budget = new WorkBudget(MovedThrough.MostWork);
        Result<ShapeWithHistory<Shape>> first = Try(anew: false, taken);
        if (first.IsSuccess || taken.Count == 0 || taken[0] is MoveWay.Anew or MoveWay.Through)
        {
            return first;
        }
        Result<ShapeWithHistory<Shape>> second = Try(anew: true, []);
        return second.IsSuccess ? second : first;

        Result<ShapeWithHistory<Shape>> Try(bool anew, List<MoveWay> ways) =>
            MeetingNothing(input, moving, moved, distance, FacesOffset(moving, moved, distance, anew, ways, budget, progress, cancellationToken), budget, cancellationToken);
    }

    // The faces of a solid moved, its rounds taken off and put back; how, into taken
    private static Result<ShapeWithHistory<Shape>> FacesOffset(Shape solid, Face[] faces, double distance, bool anew, List<MoveWay> taken, WorkBudget budget, IProgress<double>? progress,
                                                              CancellationToken cancellationToken)
    {
        Result<ShapeWithHistory<Shape>> Refused(string why, IEnumerable<Shape> shapes) =>
            Result<ShapeWithHistory<Shape>>.Failure([FacesRefused(distance, why, shapes)]);

        // 1. The rounds beside the moved faces, and no other face tangent to one; 2. the rounds taken off, the faces moved with
        // mitred joins, checked. Both inside the operation, which watches the approximations reading the faces makes
        var rounds = new List<FaceRound>();
        var unsure = new List<Face>();
        Result<ShapeWithHistory<Shape>> sharp = EngineOperation.Run<Shape>(range =>
        {
            if (RoundsBeside(solid, faces, rounds) is { } tangent)
            {
                return new EngineOutcome(false, static () => default, Failure: FacesRefused(distance, tangent.Why, [tangent.Face, tangent.Other]));
            }
            return MovedSharp(solid, faces, rounds, distance, anew, taken, unsure, budget, range);
        }, FacesRefused(distance, "the offset failed", faces.Select(static f => (Shape)f)), progress, cancellationToken, FacesWhat);
        if (!sharp.TryGetValue(out ShapeWithHistory<Shape>? movedSharp) || rounds.Count == 0)
        {
            return sharp;
        }

        // 3. Each round's edge rounded again at its radius, by Kerf's fillet and its checks
        History record = movedSharp.History.ToEngine();
        var after = new FilletLimits.Neighbours(movedSharp.Shape);
        var again = new List<EdgeFillet>();
        var edgesOf = new List<(FaceRound Round, Edge[] Edges)>();
        foreach (FaceRound round in rounds)
        {
            IReadOnlyList<Shape> ones = Images(record, round.One), twos = Images(record, round.Two);
            Edge[] meeting = [.. movedSharp.Shape.AllEdges().Where(e => after.Faces(e).Any(f => ones.Any(o => o.IsSame(f)))
                                                                         && after.Faces(e).Any(f => twos.Any(t => t.IsSame(f))))];
            if (meeting.Length == 0)
            {
                return Refused($"the faces either side of the round of {round.Radius:G6} no longer meet once moved", [round.Face]);
            }
            again.AddRange(meeting.Select(e => new EdgeFillet(e, round.Radius)));
            edgesOf.Add((round, meeting));
        }
        // Every round taken off must come back, each on its own edges: where the end of a block is in two by a notch and its top edges are rounded, the
        // history gave both of the end's faces as the same one, so one round was put back twice over and the other not at all (30.8 of 21,102 too
        // much, valid, with nothing said). A round in two pieces between the same two faces is one, and its pieces share their edge
        if (edgesOf.Where((o, i) => edgesOf.Take(i).Any(p => !(p.Round.One.IsSame(o.Round.One) && p.Round.Two.IsSame(o.Round.Two)) && p.Edges.Any(e => o.Edges.Any(f => f.IsSame(e))))).Select(static o => (Shape)o.Round.Face).ToArray() is { Length: > 0 } lost)
        {
            return Refused("the rounds beside the moved faces, taken off to move them, can't be told apart to be put back each on its own edge", lost);
        }
        Result<ShapeWithHistory<Shape>> rounded = movedSharp.Shape.Fillet(again, new FilletOptions { IsWithin = true }, progress, cancellationToken);
        if (!rounded.TryGetValue(out ShapeWithHistory<Shape>? done))
        {
            Diagnostic inner = rounded.Error!;
            return Refused($"the rounds beside the moved faces, taken off to move them, couldn't be put back at their radii: {inner.Message.TrimEnd('.')}",
                           inner.Shapes.IsDefaultOrEmpty ? rounds.Select(static r => (Shape)r.Face) : inner.Shapes);
        }
        History history = new(record);
        History filleting = done.History.ToEngine();
        // A round put back over a small face (a pin beside a boss's foot) takes it away and says nothing, but where it goes past a
        // face's end, which it warns of. A face along the rounded edge may be just as wide as its round, and used up by it
        Face[] left = [.. done.Shape.AllFaces()];
        Shape[] covered = [.. movedSharp.Shape.AllFaces().Where(f => !Images(filleting, f).Any(m => left.Any(k => k.IsSame(m)))
                                                                            && !f.AllEdges().Any(e => again.Any(r => r.Edge.IsSame(e)))).Select(static f => (Shape)f)];
        if (covered.Length > 0 && !rounded.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastFaceEnd))
        {
            return Refused("the rounds beside the moved faces, put back, cover other faces", covered);
        }
        // Only the rounds taken off come back: a round put back along a moved face is carried by the fillet over every edge that runs on smoothly
        // from its own, and where the rounds left on beside it end at a sharp edge, that edge is one (the top edges of a block rounded, a side
        // moved: the two uprights at that side came back rounded as well, 84.98 of 76,834 too little, with only offset.unverified said)
        Face[] sharpFaces = [.. movedSharp.Shape.AllFaces()];
        Shape[] own = [.. again.Select(static r => (Shape)r.Edge).Concat(again.SelectMany(static r => r.Edge.AllVertices()).Select(static v => (Shape)v))
                              .SelectMany(s => filleting.Generated(s)).Where(static g => g.Type == ShapeKind.Face)];
        Shape[] strays = [.. left.Where(f => !own.Any(o => o.IsSame(f)) && !sharpFaces.Any(b => Images(filleting, b).Any(m => m.IsSame(f)))).Select(static f => (Shape)f)];
        if (strays.Length > 0)
        {
            return Refused("the rounds beside the moved faces, put back, would round edges that weren't rounded", strays);
        }
        if (edgesOf.Where(o => o.Edges.Any(e => !filleting.Generated(e).Any(g => left.Any(f => f.IsSame(g))))).Select(static o => (Shape)o.Round.Face).ToArray() is { Length: > 0 } gone)
        {
            return Refused("the rounds beside the moved faces, taken off to move them, didn't all come back", gone);
        }
        Shape[] runInto = RunInto(movedSharp.Shape, done.Shape, filleting, edgesOf);
        history.Merge(filleting, keepsMakers: true);
        // Each new round generated by the old round whose two faces meet at its edge, not by any other of its radius
        foreach ((FaceRound round, Edge[] edges) in edgesOf)
        {
            foreach (Edge edge in edges)
            {
                foreach (Shape made in filleting.Generated(edge))
                {
                    if (made.Type == ShapeKind.Face)
                    {
                        history.AddGenerated(round.Face, made);
                    }
                }
            }
        }
        Shape result = done.Shape;
        // The fillet's warnings carried: a round put back past the end of a face beside it, as lane FF builds it (decision 3183), says so
        System.Collections.Immutable.ImmutableArray<Diagnostic> warned = [.. sharp.Diagnostics.Concat(rounded.Diagnostics).Where(static d => !d.IsError)];
        if (runInto.Length > 0 && !warned.Any(static d => d.Code == FilletDiagnostics.PastFaceEnd))
        {
            warned = warned.Add(Diagnostic.Warning(OffsetDiagnostics.Unverified, "The faces' offset couldn't be checked where a round beside a moved face, put back, runs into a face it wasn't beside.")
                                          .WithShapes(runInto));
        }
        return EngineOperation.Run<Shape>(_ => new EngineOutcome(true, () => result, history, Valid: true, Warnings: warned),
                                          FacesRefused(distance, "the offset failed", faces.Select(static f => (Shape)f)), progress, cancellationToken);
    }

    // The rounds put back that now meet a face their edges had no vertex with (another boss's round, its foot overlapping theirs), each
    // as it was before the move. The fillet joins the two, and the solid can hold more than both alone, so it isn't taken on trust
    private static Shape[] RunInto(Shape sharp, Shape result, History filleting, List<(FaceRound Round, Edge[] Edges)> edgesOf)
    {
        Face[] before = [.. sharp.AllFaces()], after = [.. result.AllFaces()];
        var run = new List<Shape>();
        foreach ((FaceRound round, Edge[] edges) in edgesOf)
        {
            Face[] made = [.. after.Where(f => edges.Any(e => filleting.Generated(e).Any(g => g.IsSame(f))))];
            Vertex[] ends = [.. edges.SelectMany(static e => e.AllVertices())];
            bool AtAnEnd(Shape shape) => shape.AllVertices().Any(v => ends.Any(w => w.IsSame(v)));
            bool Expected(Face face) => before.Any(f => AtAnEnd(f) && Images(filleting, f).Any(m => m.IsSame(face)))
                                        || edgesOf.SelectMany(static o => o.Edges).Any(e => AtAnEnd(e) && filleting.Generated(e).Any(g => g.IsSame(face)))
                                        || ends.Any(v => filleting.Generated(v).Any(g => g.IsSame(face)));
            if (after.Any(f => made.Any(m => MovedFacesMeet.SharesVertex(m, f)) && !Expected(f)))
            {
                run.Add(round.Face);
            }
        }
        return [.. run];
    }

    // The rounds beside the moved faces, into rounds; the moved face and its neighbour where one is tangent to it and isn't a round
    private static (Face Face, Face Other, string Why)? RoundsBeside(Shape solid, Face[] faces, List<FaceRound> rounds)
    {
        var neighbours = new FilletLimits.Neighbours(solid);
        foreach (Face face in faces)
        {
            foreach (Edge edge in neighbours.Edges(face))
            {
                foreach (Face other in neighbours.Faces(edge))
                {
                    // (a face in the plane of a flat one is a piece of it that stays, a step up or down once it moves: decision 88301)
                    if (other.IsSame(face) || faces.Any(f => f.IsSame(other)) || rounds.Any(r => r.Face.IsSame(other)) || !TangentAlong(edge, face, other)
                        || InPlaneOf(face, other))
                    {
                        continue;
                    }
                    if (RoundBeside(neighbours, other, face, out bool chained) is not { } round)
                    {
                        return (face, other, chained
                            ? "a round beside a moved face runs on into other rounds (a chain of rounds, or a corner's blend, as where every edge "
                              + "of a box is rounded), which moving faces doesn't build yet"
                            : "a face beside a moved one meets it tangentially and isn't a round (a cylinder, torus or sphere tangent to it and to "
                              + "one other face), so what it should become isn't known");
                    }
                    rounds.Add(round);
                }
            }
        }
        return null;
    }

    // The solid with its rounds taken off and the faces moved, sharp; checked against the distance and the moved faces' areas
    private static EngineOutcome MovedSharp(Shape solid, Face[] faces, List<FaceRound> rounds, double distance, bool anew, List<MoveWay> taken, List<Face> unsure, WorkBudget budget,
                                            ProgressRange range)
    {
        EngineOutcome Refused(string why, IEnumerable<Shape> shapes) =>
            new(false, static () => default, Failure: FacesRefused(distance, why, shapes));

        Shape sharp = solid;
        History history = new();
        if (rounds.Count > 0)
        {
            var defeaturing = new Defeaturing();
            defeaturing.SetShape(solid);
            foreach (FaceRound round in rounds)
            {
                defeaturing.AddFaceToRemove(round.Face);
            }
            defeaturing.Build(range);
            if (!defeaturing.IsDone || defeaturing.History() is not { } removed || defeaturing.Shape().AllSolids().Length != 1)
            {
                return Refused("the rounds beside the moved faces couldn't be taken off to move the faces under them", rounds.Select(static r => (Shape)r.Face));
            }
            sharp = defeaturing.Shape().AllSolids()[0];
            history = removed;
            // Each round's two faces must meet where it was
            var plain = new FilletLimits.Neighbours(sharp);
            foreach (FaceRound round in rounds)
            {
                IReadOnlyList<Shape> ones = Images(history, round.One), twos = Images(history, round.Two);
                if (!sharp.AllEdges().Any(e => plain.Faces(e).Any(f => ones.Any(o => o.IsSame(f))) && plain.Faces(e).Any(f => twos.Any(t => t.IsSame(f)))))
                {
                    return Refused("a face tangent to a moved one, taken for a round, doesn't leave two faces meeting at an edge when it's taken off, so it isn't "
                                   + "a round of an edge and what it should become isn't known", [round.Face]);
                }
            }
        }
        var images = new List<Face>();
        foreach (Face face in faces)
        {
            IReadOnlyList<Shape> image = Images(history, face);
            if (image.Count != 1)
            {
                return Refused("a moved face was split or lost when the rounds beside it were taken off", [face]);
            }
            // (as it is in the solid: a history gives a face without the way it faces there, and which side is out was then taken from its surface)
            Face there = sharp.AllFaces().FirstOrDefault(f => f.IsSame(image[0]));
            images.Add(there.IsDefault ? ShapeCasts.Face(image[0]) : there);
        }

        // Each way of moving them in turn, until one's solid passes every check. What stopped the last is what's said, with what stopped
        // the one before it that kept the solid's faces and edges
        (string Why, IEnumerable<Shape> Shapes)? stopped = null, judged = null;
        string? inPlace = null;
        foreach ((MoveWay way, SharpMove? made, string? why, int of) in Ways(sharp, images, distance, anew, budget, range))
        {
            var doubted = new List<Face>();
            (string Why, IEnumerable<Shape> Shapes)? problem = made is null
                ? (why!, of < 0 ? faces.Select(static f => (Shape)f) : [faces[of]])
                : Unswept(sharp, faces, images, made, way, distance, doubted, budget, range);
            if (problem is null)
            {
                unsure.AddRange(doubted);
                taken.Add(way);
                history.Merge(made!.History, keepsMakers: true);
                Shape built = made.Solid;
                // (the faces as the caller gave them: the judge has their images in the solid with its rounds off)
                IEnumerable<Diagnostic> through = OffsetDiagnostics.Said([.. made.Opened.Select(o => (images.FindIndex(i => i.IsSame(o.Face)) is >= 0 and var at ? faces[at] : o.Face, o.At))],
                                                                         f => faces.Any(g => g.IsSame(f)), "A moved face",
                                                                         unread: [.. made.Unread.Select(o => (images.FindIndex(i => i.IsSame(o.Face)) is >= 0 and var at ? faces[at] : o.Face, o.At))]);
                return new EngineOutcome(true, () => built, history, Valid: true, Warnings: unsure.Count == 0 ? [.. through] :
                    [.. through, Diagnostic.Warning(OffsetDiagnostics.Unverified, "The faces' offset couldn't be checked for whether the moved faces sweep over the whole of the faces gone from it.")
                               .WithShapes(unsure.Select(static f => (Shape)f))]);
            }
            // Why it couldn't be made as what the faces pass through says least of what is wrong with the move
            stopped = way == MoveWay.Through && stopped is not null ? stopped : problem;
            inPlace = way == MoveWay.InPlace ? problem.Value.Why : inPlace;
            // (a solid that was made and isn't what the rule gives says most: what the move would do, not how a way of making it failed)
            judged = made is null && of == Unruly ? problem : judged;
        }
        (string last, IEnumerable<Shape> shapes) = stopped!.Value;
        string all = judged is { } verdict ? verdict.Why : inPlace is null || inPlace == last ? last : $"{last}; with the faces and edges it has, {inPlace}";
        // (stopped, not shown wrong: said, so that the shape isn't blamed for it)
        return Refused(budget.RanOut is { } ran ? $"{all}; and whether it can be made by adding or taking away what the faces pass through isn't known: {ran}" : all, shapes);
    }

    // Why a solid with its faces moved isn't what they sweep, or null: the volume what the moved faces' areas between give. The solid swept
    // by faces moved along their normals has a volume of their area at each distance on the way, added up. That lies between the areas
    // before and after, times the distance, but where the area grows and then shrinks (decision 3738)
    private static (string Why, IEnumerable<Shape> Shapes)? Unswept(Shape sharp, Face[] faces, List<Face> images, SharpMove made, MoveWay way, double distance, List<Face> unsure, WorkBudget budget,
                                                                    ProgressRange range)
    {
        double before = AreaOf(images), after = made.Area;
        double volumeBefore = MeasureOperations.IntegrateVolumeOrThrow(sharp, FacesPrecise);
        double change = MeasureOperations.IntegrateVolumeOrThrow(made.Solid, FacesPrecise) - volumeBefore, size = Math.Abs(distance);
        double low = Math.Min(before, after), high = Math.Max(before, after), slack = 1e-6 * high * size + 1e-9 * volumeBefore;
        bool between = change * Math.Sign(distance) >= low * size - slack && change * Math.Sign(distance) <= high * size + slack;
        (Face Face, bool? Swept)[] gone = [.. made.Gone.Select(f => (f, StillCrossed(f) ? false : SweptOver(f, sharp, images, made, distance))).Where(static g => g.Item2 != true)];
        // (the areas on the way are exact among flat faces, and an estimate elsewhere: too loose to overrule a point shown not to be swept, as
        // where a round side moved in to 0.065 short of a notch's floor lost the notch)
        if ((!between || gone.Length > 0) && (gone.Any(static g => g.Swept == false) && !AmongFlat(sharp, images)
                                              || !SweptByAreasBetween(sharp, images, way, distance, before, after, change, slack, budget, range)))
        {
            if (gone.Any(static g => g.Swept == false))
            {
                return ("faces the moved ones don't sweep over are gone from the result", gone.Where(static g => g.Swept == false).Select(static g => (Shape)g.Face));
            }
            if (!between)
            {
                return ($"its volume changed by {change:G9}, where the moved faces' areas, {before:G9} before and {after:G9} after, "
                        + $"give between {low * distance:G9} and {high * distance:G9}, and those on the way don't account for it", faces.Select(static f => (Shape)f));
            }
            // Not shown wrong, and the volume is what the areas allow: given, and said
            unsure.AddRange(gone.Select(static g => g.Face));
        }
        return null;

        // (points alone miss a nick between them: a face that crosses a moved one where it now is hasn't been swept over whole)
        bool StillCrossed(Face face) => made.Moved.Any(m => MovedFacesMeet.Between(m, face) == MovedFacesMeet.Meeting.Crossing);
    }

    // The faces' area, each to AreaPrecise's error, a tenth of what the slack allows for: by a fixed number of points, as
    // it was, the area inside a spline of 10 to 15 points was up to 1.3e-4 out, and a right solid refused (issue 199)
    private static double AreaOf(IEnumerable<Face> faces) => faces.Sum(static f => MeasureOperations.IntegrateAreaOrThrow(f, AreaPrecise));

    // Whether a change of volume is what the moved faces' areas on the way add up to (decision 3738; issue 183). Flat faces among flat
    // faces have corners that move evenly, so an area that is a quadratic in the distance, whose sum Simpson's rule gives exactly from
    // the area halfway. Any other's isn't, so its quarters are taken too, and the sum held to within what they changed it by, many
    // times what they leave. The faces are moved that far to measure them: work done only for a solid otherwise refused
    private static bool SweptByAreasBetween(Shape sharp, List<Face> images, MoveWay way, double distance, double before, double after, double change, double slack, WorkBudget budget, ProgressRange range)
    {
        // (part of the way by what they pass through says nothing of a solid made otherwise: past a pin, whose area comes in at once, the sum is
        // loose enough to pass one that lost the pin)
        double? Area(double part) =>
            Ways(sharp, images, distance * part, anew: false, budget, range, throughFirst: way == MoveWay.Through).FirstOrDefault(w => w.Made is not null && (way == MoveWay.Through || w.Way != MoveWay.Through)).Made?.Area;
        if (Area(0.5) is not { } half)
        {
            return false;
        }
        double sum = distance * (before + 4 * half + after) / 6;
        if (AmongFlat(sharp, images))
        {
            return Math.Abs(change - sum) <= slack;
        }
        if (Area(0.25) is not { } quarter || Area(0.75) is not { } last)
        {
            return false;
        }
        double finer = distance * (before + 4 * quarter + 2 * half + 4 * last + after) / 12;
        return Math.Abs(change - finer) <= Math.Abs(finer - sum) + slack;
    }

    // Whether faces, and those beside them, are all flat
    private static bool AmongFlat(Shape solid, List<Face> faces)
    {
        var neighbours = new FilletLimits.Neighbours(solid);
        return faces.SelectMany(neighbours.Edges).SelectMany(neighbours.Faces).All(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane);
    }

    // Whether the moved faces sweep over the whole of a face, by points of it. Swept: each lies on the way of one of them, from where it was to
    // where it is. Not swept, shown by one point: no moved face's surface passes it within the distance, or it lies the wrong side of the
    // result's boundary, outside where the faces add and inside where they take away. Otherwise not known: null
    private static bool? SweptOver(Face face, Shape sharp, List<Face> images, SharpMove made, double distance)
    {
        var neighbours = new FilletLimits.Neighbours(sharp);
        bool[] straight = [.. images.Select(i => MovedFacesMeet.Straight(i, neighbours))];
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        var points = new List<Point3D>(face.AllVertices().Select(static v => v.Point));
        for (int i = 0; i < 25 && Tool.Surface(face) is { } surface; i++)
        {
            Point3D p = surface.Value(u0 + (u1 - u0) * (i % 5 + 0.5) / 5, v0 + (v1 - v0) * (i / 5 + 0.5) / 5);
            if (Kerf.Engine.Classification.LooseFaces.IsOn(face, p, Tolerances.Linear) == true)
            {
                points.Add(p);
            }
        }
        bool? swept = points.Count > 0 ? true : null;
        foreach (Point3D p in points)
        {
            bool? passed = false;
            for (int i = 0; i < images.Count && passed != true; i++)
            {
                bool? by = Passed(images[i], made.Moved[i], straight[i], p, distance);
                passed = by == true ? true : by is null ? null : passed;
            }
            if (passed == false || passed is null && Kerf.Engine.Classification.KeptClassifiers.Decided(made.Solid, p, Tolerances.Linear) == (distance > 0 ? Containment.Out : Containment.In))
            {
                return false;
            }
            swept = passed is null ? null : swept;
        }
        return swept;
    }

    // Whether a moved face passes a point: true where the point lies over the face both where it was and where it is, false where
    // the face's whole surface doesn't pass it within the distance, or where the faces beside it run straight along its normals, so
    // that its outline only grows or only shrinks, and the point lies over it at neither; null otherwise
    private static bool? Passed(Face before, Face after, bool straight, Point3D point, double distance)
    {
        if (Tool.Surface(before) is not { } surface)
        {
            return null;
        }
        var project = new ProjectPointOnSurface(point, surface);
        // A spline's surface ends, and beyond it nothing is known
        bool? passed = project.IsDone && project.NbPoints() > 0
                       && new FaceSurfaceAdaptor(before).GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus
            ? false : null;
        for (int i = 1; project.IsDone && i <= project.NbPoints(); i++)
        {
            project.Parameters(i, out double u, out double v);
            surface.D1(u, v, out Point3D foot, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            if (!(normal.Magnitude > 0))
            {
                passed = null;
                continue;
            }
            normal = normal * ((before.Orientation == Orientation.Reversed ? -1 : 1) * Math.Sign(distance) / normal.Magnitude);
            double way = new Vector3D(foot, point).Dot(normal);
            if (way < -1e-6 || way > Math.Abs(distance) + 1e-6)
            {
                continue;
            }
            bool? over = Kerf.Engine.Classification.LooseFaces.IsOn(before, foot, 1e-6);
            bool? overAfter = Kerf.Engine.Classification.LooseFaces.IsOn(after, foot + normal * Math.Abs(distance), 1e-6);
            if (over == true && overAfter == true)
            {
                return true;
            }
            passed = straight && over == false && overAfter == false ? passed : null;
        }
        return passed;
    }

    // The sharp solid with the faces moved: the solid, its history from the sharp one, the moved faces in it and their area, and the
    // sharp solid's faces that it has none of
    private sealed record SharpMove(Solid Solid, History History, Face[] Moved, double Area, Face[] Gone, List<(Face Face, Point3D At)> Opened, List<(Face Face, Point3D At)> Unread);

    // How the faces were moved: made one with a flat face they come level with; kept with their edges and corners; every face made again; or
    // by what they pass through, added or taken away
    private enum MoveWay { Level, InPlace, Anew, Through }

    // The faces moved on the sharp solid, each once and at the distance from where it was, by each way in turn that is asked for: or why
    // not, and which face's fault it is (-1 for all of them)
    private static IEnumerable<(MoveWay Way, SharpMove? Made, string? Why, int Of)> Ways(Shape sharp, List<Face> images, double distance, bool anew, WorkBudget budget, ProgressRange range,
                                                                                        bool throughFirst = false)
    {
        // One piece of a flat face moved, with a piece in its plane that stays: only a wall between them makes it (decision 88301)
        var beside = new FilletLimits.Neighbours(sharp);
        bool pieces = images.Any(i => MovedFacesMeet.FlatNormal(i) is not null
                                      && beside.Edges(i).SelectMany(beside.Faces).Any(f => !images.Any(o => o.IsSame(f)) && InPlaneOf(i, f)));
        if (!anew && !pieces)
        {
            // Where a flat face comes level with another it touches, the two are made one (decision 86602)
            if (MovedLevel.Make(sharp, images, distance) is { } level && Moved(level.Solid, level.History, sharp, images, distance) is { Made: { } flush })
            {
                yield return (MoveWay.Level, flush with { Gone = [] }, null, -1);
            }
            // Where the solid keeps its faces, edges and corners, they are only moved, and what the move doesn't reach isn't made again (decision 86601)
            MovedInPlace inPlace = MovedInPlace.Make(sharp, images, distance);
            (SharpMove? there, string? why, int of) = inPlace.Solid is { } solid ? Checked(solid, inPlace, sharp, images, distance) : (null, inPlace.Why, -1);
            yield return (MoveWay.InPlace, there, why, of);
        }
        // (part of the way for a solid made by what the faces pass through: making every face again can take a hundred times as long)
        if (throughFirst)
        {
            foreach (var one in Through())
            {
                yield return one;
            }
        }
        if (!pieces)
        {
            (SharpMove? Made, string? Why, int Of) again;
            try
            {
                again = MovedAnew(sharp, images, distance, range);
            }
            catch (Exception e) when (Refusal.IsFailure(e))
            {
                again = (null, "OCCT's offset failed: something it looked for in a surface, a curve or the solid isn't there", -1);
            }
            yield return (MoveWay.Anew, again.Made, again.Why, again.Of);
        }

        if (!throughFirst)
        {
            foreach (var one in Through())
            {
                yield return one;
            }
        }

        // Where the solid's faces, edges or corners change on the way (decision 88301)
        IEnumerable<(MoveWay Way, SharpMove? Made, string? Why, int Of)> Through()
        {
            foreach (MovedThrough.Outcome through in PassedThrough(sharp, images, distance, budget))
            {
                (SharpMove? made, string? why, int of) = through is { Solid: { } solid, History: { } history }
                    ? Validity.Problem(solid, FacesWhat) is { } invalid ? (null, $"the result isn't valid: {invalid.Message.TrimEnd('.')}", -1)
                        : Moved(solid, history, sharp, images, distance)
                    : (null, through.Why, through.Unruly ? Unruly : -1);
                yield return (MoveWay.Through, made, why, of);
            }
        }
    }

    // The faces moved by the prisms they sweep, or by the pieces of the layers they go through
    private static IEnumerable<MovedThrough.Outcome> PassedThrough(Shape sharp, List<Face> images, double distance, WorkBudget budget)
    {
        // An extruded side is carried on by its own surface in the second way, and stays one face; a prism's side beside it stays another
        var beside = new FilletLimits.Neighbours(sharp);
        bool extruded = images.SelectMany(beside.Edges).SelectMany(beside.Faces).Any(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.SurfaceOfExtrusion);
        Func<MovedThrough.Outcome> prism = () => MovedThrough.ByPrism(sharp, images, distance), cells = () =>
        {
            var to = new List<(Face, Surface)>();
            foreach (Face image in images)
            {
                if (MovedInPlace.SurfaceAt(image, distance) is not { } surface)
                {
                    return "a moved face's surface closes up";
                }
                to.Add((image, surface));
            }
            return MovedThrough.ByCells(sharp, to, pull: null);
        };
        yield return MovedThrough.Within(budget, extruded ? cells : prism);
        yield return MovedThrough.Within(budget, extruded ? prism : cells);
    }

    // The faces moved by making every face of the solid again, as OCCT's offset does. The loops join corners only within their
    // tolerances, so that a step a thousandth high isn't closed; where that makes nothing, as OCCT's do, within 0.001 (decision 3739)
    private static (SharpMove? Made, string? Why, int Of) MovedAnew(Shape sharp, List<Face> images, double distance, ProgressRange range)
    {
        var near = new MakeOffset { LoopsByTolerances = true };
        try
        {
            // Where nothing was kept apart that OCCT would have joined, its loops would fail the same way
            if (MovedBy(near, sharp, images, distance, range) is var made && (made.Made is not null || !near.LoopsKeptApart))
            {
                return made;
            }
        }
        catch (Exception e) when (near.LoopsKeptApart && (ExpectedFailures.Is(e) || Refusal.IsFailure(e)))
        {
            // Made as OCCT makes it, which fails for its own reason if it does
        }
        return MovedBy(new MakeOffset(), sharp, images, distance, range);
    }

    private static (SharpMove? Made, string? Why, int Of) MovedBy(MakeOffset offset, Shape sharp, List<Face> images, double distance, ProgressRange range)
    {
        offset.Initialize(sharp, 0, Precision.Confusion(), OffsetMode.Skin, false, selfInter: false, JoinKind.Intersection);
        foreach (Face image in images)
        {
            offset.SetOffsetOnFace(image, distance);
        }
        offset.MakeOffsetShape(range);
        if (!offset.IsDone)
        {
            return (null, $"OCCT's offset failed ({StatusDiagnostics.ToDiagnostic(offset.Error())?.Message.TrimEnd('.')})", -1);
        }
        Shape skin = offset.Shape();
        Solid moved;
        if (skin.AllSolids().Length == 1)
        {
            moved = skin.AllSolids()[0];
        }
        else if (skin.AllShells().Length == 1)
        {
            moved = BrepLibrary.ClosedSolidOriented(new MakeSolid(skin.AllShells()[0]).Solid(), out bool oriented);
            if (!oriented)
            {
                return (null, "the moved faces don't close a solid", -1);
            }
        }
        else
        {
            return (null, "the moved faces don't make one solid", -1);
        }
        (SharpMove? Made, string? Why, int Of) made = Checked(moved, new MovedFacesHistory(offset), sharp, images, distance);
        if (made.Made is { } run && RunOff(sharp, images, run) is { } off)
        {
            return (null, off, -1);
        }
        return made.Made is { } whole && LostClear(sharp, images, whole, distance) is { } lost
            ? (null, $"faces clear of the moved ones came out changed: the edge between {lost}, is gone", -1)
            : made;
    }

    // An edge of the sharp solid that the move can't have reached and the result hasn't: described by its faces. OCCT's offset makes
    // every face again, moved or not, and can lose one where two of them cross (issue 231, decision 86601). What a move adds or takes
    // away lies within the distance of the moved faces, where they were or where they are
    private static string? LostClear(Shape sharp, List<Face> images, SharpMove made, double distance)
    {
        var neighbours = new FilletLimits.Neighbours(sharp);
        (Edge Edge, BoundingBox Box)[] now = [.. made.Solid.AllEdges().Where(static e => !e.IsDegenerate).Select(static e => (e, e.BoundsOrThrow(optimal: false)))];
        foreach (Edge edge in sharp.AllEdges())
        {
            if (edge.IsDegenerate || neighbours.Faces(edge) is not { Count: 2 } faces)
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            Point3D middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            Vertex at = new MakeVertex(middle).Vertex();
            double near = 10 * Math.Max(Tolerances.Linear, Tool.Tolerance(edge));
            if (now.Any(e => e.Box.Enlarged(near).Contains(middle) && MeasureOperations.DistanceBetween(e.Edge, at).TryGetValue(out DistanceResult? d) && d.Value <= near))
            {
                continue;
            }
            double reach = Math.Abs(distance) * (1 + 1e-6) + near;
            if (images.Concat(made.Moved).All(f => MeasureOperations.DistanceBetween(f, at).TryGetValue(out DistanceResult? d) && d.Value > reach))
            {
                return $"{OffsetReach.Describe(faces[0])} and {OffsetReach.Describe(faces[1])}";
            }
        }
        return null;
    }

    // What was made of the sharp solid, if it is valid and each moved face is once in it, at the distance
    private static (SharpMove? Made, string? Why, int Of) Checked(Solid moved, History.IAlgorithm by, Shape sharp, List<Face> images, double distance)
    {
        if (Validity.Problem(moved, FacesWhat) is { } invalid)
        {
            return (null, $"the result isn't valid: {invalid.Message.TrimEnd('.')}", -1);
        }
        return Moved(moved, MakerOutcome.HistoryOf(by, [sharp]), sharp, images, distance);
    }

    // A flat or round face of the result that doesn't lie on the surface of the face it was, by points of it, and is to stay where it was: OCCT
    // runs a face on straight where it asks for more of its surface than there is of it (decision 86601)
    private static string? RunOff(Shape sharp, List<Face> images, SharpMove made)
    {
        foreach (Face face in sharp.AllFaces())
        {
            if (images.Any(i => i.IsSame(face)) || Off(face) is null)
            {
                continue;
            }
            foreach (Shape image in Images(made.History, face))
            {
                if (image.Type == ShapeKind.Face && !image.IsSame(face) && made.Solid.AllFaces().Any(f => f.IsSame(image)) && Away(face, ShapeCasts.Face(image), 0) is { } off)
                {
                    return $"{OffsetReach.Describe(face)}, which wasn't moved, comes out as much as {off:G6} off its surface";
                }
            }
        }
        return null;
    }

    // In place of a face's number, for a solid that was made and isn't what the rule of decision 88309 gives: all the faces' fault
    private const int Unruly = -2;

    private static (SharpMove? Made, string? Why, int Of) Moved(Solid moved, History offsetting, Shape sharp, List<Face> images, double distance)
    {
        var movedFaces = new List<Face>();
        for (int i = 0; i < images.Count; i++)
        {
            IReadOnlyList<Shape> made = Images(offsetting, images[i]);
            Face[] inResult = [.. moved.AllFaces().Where(f => made.Any(m => m.IsSame(f)))];
            if (inResult.Length != 1)
            {
                return (null, "a moved face was closed up or split by its neighbours: the distance is more than fits", i);
            }
            if (Away(images[i], inResult[0], Math.Abs(distance)) is { } off)
            {
                return (null, $"a moved face lies {off:G6} from where it was, not {Math.Abs(distance):G6}", i);
            }
            movedFaces.Add(inResult[0]);
        }
        var opened = new List<(Face Face, Point3D At)>();
        var unread = new List<(Face Face, Point3D At)>();
        if (MovedThrough.Judged(sharp, moved, [.. images.Select(i => (Face: i, To: MovedInPlace.SurfaceAt(i, distance))).Where(static i => i.To is not null).Select(static i => (i.Face, i.To!))], pull: null, opened, unread: unread, asksLeft: true) is { } ledge)
        {
            return (null, ledge, Unruly);
        }
        Face[] kept = [.. moved.AllFaces()];
        return (new SharpMove(moved, offsetting, [.. movedFaces], AreaOf(movedFaces),
                              [.. sharp.AllFaces().Where(f => !Images(offsetting, f).Any(m => kept.Any(k => k.IsSame(m))))], opened, unread), null, -1);
    }

    // BRepOffset_MakeOffset's history with each face's offset, which it says it generated, said to be the face modified: here a
    // face moved, or one beside it stretched, is the same face where it now is
    private sealed class MovedFacesHistory(MakeOffset offset) : History.IAlgorithm
    {
        public bool IsDeleted(in Shape s) => offset.IsDeleted(s);

        public IEnumerable<Shape> Modified(in Shape s) =>
            s.Type == ShapeKind.Face ? [.. offset.Modified(s), .. offset.Generated(s).Where(static g => g.Type == ShapeKind.Face)] : offset.Modified(s);

        public IEnumerable<Shape> Generated(in Shape s) =>
            s.Type == ShapeKind.Face ? offset.Generated(s).Where(static g => g.Type != ShapeKind.Face) : offset.Generated(s);
    }

    // The shapes a history makes of a shape: what it was modified into, or the shape itself if it was left alone
    private static IReadOnlyList<Shape> Images(History history, Shape shape)
    {
        IReadOnlyList<Shape> modified = history.Modified(shape);
        return modified.Count > 0 ? modified : history.IsRemoved(shape) ? [] : [shape];
    }

    // How far a point is off a flat or round face's surface, along its normal: from either side of a cone's point or of a torus's axis. Null for
    // any other face
    private static Func<Point3D, double[]>? Off(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face);
        (CoordinateSystem Frame, Func<double, double, double[]> Of)? at = surface.GetType() switch
        {
            SurfaceKind.Plane => (surface.Plane().CoordinateSystem, static (_, z) => [z]),
            SurfaceKind.Cylinder when surface.Cylinder() is var c => (c.CoordinateSystem, (r, _) => [r - c.Radius]),
            SurfaceKind.Cone when surface.Cone() is var c && Math.SinCos(c.SemiAngle.Radians) is var (sin, cos) =>
                (c.CoordinateSystem, (r, z) => [(r - c.ReferenceRadius) * cos - z * sin, (-r - c.ReferenceRadius) * cos - z * sin]),
            SurfaceKind.Sphere when surface.Sphere() is var b => (b.CoordinateSystem, (r, z) => [Math.Sqrt(r * r + z * z) - b.Radius]),
            SurfaceKind.Torus when surface.Torus() is var t =>
                (t.CoordinateSystem, (r, z) => [Math.Sqrt((r - t.MajorRadius) * (r - t.MajorRadius) + z * z) - t.MinorRadius, Math.Sqrt((r + t.MajorRadius) * (r + t.MajorRadius) + z * z) - t.MinorRadius]),
            _ => null,
        };
        if (at is not { } its)
        {
            return null;
        }
        Point3D origin = its.Frame.Origin;
        var axis = new Vector3D(its.Frame.ZDirection);
        return p =>
        {
            var from = new Vector3D(origin, p);
            double z = from.Dot(axis);
            return its.Of((from - axis * z).Magnitude, z);
        };
    }

    // How far the moved face's surface is off the distance from the face's own, at 25 points across it, and along its edges where the face is
    // a flat or a round one; null where it's within a hair
    private static double? Away(Face before, Face after, double distance)
    {
        if (Tool.Surface(before) is not { } original || Tool.Surface(after) is not { } surface)
        {
            return double.NaN;
        }
        BrepTools.UVBounds(after, out double u0, out double u1, out double v0, out double v1);
        double worst = 0;
        for (int i = 0; i < 25; i++)
        {
            var project = new ProjectPointOnSurface(surface.Value(u0 + (u1 - u0) * (i / 5 + 0.5) / 5, v0 + (v1 - v0) * (i % 5 + 0.5) / 5), original);
            double at = project.IsDone ? project.LowerDistance() : double.PositiveInfinity;
            worst = Math.Max(worst, Math.Abs(at - distance));
        }
        if (Off(before) is { } off)
        {
            // OCCT carries a round face on straight from where it leaves off, a sliver that the points across it can all miss
            foreach (Edge edge in after.AllEdges())
            {
                if (Tool.CurveOnSurface(edge, after, out double first, out double last) is { } curve)
                {
                    for (int i = 0; i <= 8; i++)
                    {
                        Point2D uv = curve.Value(first + (last - first) * i / 8);
                        worst = Math.Max(worst, off(surface.Value(uv.X, uv.Y)).Min(o => Math.Abs(Math.Abs(o) - distance)));
                    }
                }
            }
        }
        return worst <= Math.Max(1e-7, 1e-7 * distance) ? null : distance + worst;
    }

    // Whether two faces meet along the edge without a crease, by their normals at three points of it
    private static bool TangentAlong(Edge edge, Face one, Face two)
    {
        if (Tool.Surface(one) is not { } a || Tool.Surface(two) is not { } b
            || Tool.CurveOnSurface(edge, one, out double first, out double last) is not { } onA
            || Tool.CurveOnSurface(edge, two, out double firstB, out double lastB) is not { } onB)
        {
            return false;
        }
        foreach (double f in new[] { 0.25, 0.5, 0.75 })
        {
            double t = first + (last - first) * f;
            Point2D p = onA.Value(t), q = onB.Value(Math.Clamp(t, Math.Min(firstB, lastB), Math.Max(firstB, lastB)));
            a.D1(p.X, p.Y, out _, out Vector3D au, out Vector3D av);
            b.D1(q.X, q.Y, out _, out Vector3D bu, out Vector3D bv);
            Vector3D n1 = au.Cross(av), n2 = bu.Cross(bv);
            if (n1.Cross(n2).Magnitude > 1e-6 * Math.Max(n1.Magnitude * n2.Magnitude, 1e-300))
            {
                return false;
            }
        }
        return true;
    }

    // Whether two faces are flat and lie in one plane, looking the same way
    private static bool InPlaneOf(Face one, Face two) =>
        MovedFacesMeet.FlatNormal(one) is { } a && MovedFacesMeet.FlatNormal(two) is { } b && a.Dot(b) > 1 - 1e-12
        && Math.Abs(new Vector3D(new FaceSurfaceAdaptor(one).Plane().Origin, new FaceSurfaceAdaptor(two).Plane().Origin).Dot(a)) <= Tolerances.Linear;

    private static bool IsRoundSurface(Face face) =>
        new FaceSurfaceAdaptor(face).GetType() is SurfaceKind.Cylinder or SurfaceKind.Torus or SurfaceKind.Sphere;

    // The round a face is, beside the moved face: a cylinder, torus or sphere tangent to it and to one other face; null otherwise
    private static FaceRound? RoundBeside(FilletLimits.Neighbours neighbours, Face face, Face moved, out bool chained)
    {
        chained = false;
        var surface = new FaceSurfaceAdaptor(face);
        double radius = surface.GetType() switch
        {
            SurfaceKind.Cylinder => surface.Cylinder().Radius,
            SurfaceKind.Torus => surface.Torus().MinorRadius,
            SurfaceKind.Sphere => surface.Sphere().Radius,
            _ => double.NaN,
        };
        if (double.IsNaN(radius))
        {
            return null;
        }
        Face? two = null;
        foreach (Edge edge in neighbours.Edges(face))
        {
            foreach (Face other in neighbours.Faces(edge))
            {
                if (other.IsSame(face) || other.IsSame(moved) || !TangentAlong(edge, face, other))
                {
                    continue;
                }
                if (two is not null && !two.Value.IsSame(other))
                {
                    // Tangent to more than two faces: a round running on into others, where those are rounds too
                    chained = IsRoundSurface(other) || IsRoundSurface(two.Value);
                    return null;
                }
                two = other;
            }
        }
        return two is { } found ? new FaceRound(face, radius, moved, found) : null;
    }
}
