// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Features;

/// <summary>
/// Some of a shape's faces divided by curves lying on them, or where another shape's faces meet them (decision 89501).
/// </summary>
/// <remarks>
/// <para>
/// The cut is what of the curves, or of the crossing with the other shape's faces, lies inside a given face. A result is given only
/// where every piece of the cut borders two different pieces of its face, the pieces' areas sum to the face's, no other face is
/// divided and, for a solid, its volume is unchanged. So a curve that ends inside a face, one that joins its outline to a hole,
/// and a crossing part of which was lost are refused, never left out. So is a curve that passes over a given face without lying on it.
/// </para>
/// <para>
/// A seam is where a round surface's parameters start, not a cut and not an edge. Pieces of a face that meet along a seam the cut
/// doesn't run along are joined again; what of the cut runs along a seam is inside the face, and has to divide it as any other does;
/// and a seam of the other shape's divides nothing. So a result doesn't hang on where a seam lies. A face that only touches a given
/// one, or lies in its surface, divides it at its own edges alone.
/// </para>
/// </remarks>
public static class FaceSplits
{
    private const string OwnCurve = "A curve to split a face by must lie on it, and run right across it or close on itself";

    // The crossings are made and the pieces kept apart: unifying would join them again
    private static readonly BooleanOptions Apart = new() { Simplify = false };

    /// <summary>
    /// <paramref name="shape"/> with each of <paramref name="faces"/>, its own, divided by <paramref name="by"/>: where its faces
    /// meet them, as they stand, or, where it has none, along its edges, which lie on them. Only those faces are divided. One that
    /// isn't divided while another is stays as it was, with the warning <see cref="FeatureDiagnostics.FaceNotSplit"/>.
    /// </summary>
    /// <returns>The shape and its history, or a failure: <see cref="FeatureDiagnostics.NotSplit"/> where no face is divided, or a
    /// piece of the cut bounds nothing; the Booleans' own; or <c>kerf.invalid-result</c>, where the result isn't the shape divided.</returns>
    /// <exception cref="ArgumentException">A shape is null, there are no faces, one isn't the shape's, or <paramref name="by"/> has neither faces nor edges.</exception>
    public static Result<ShapeWithHistory<Shape>> SplitFaces(Shape shape, IEnumerable<Face> faces, Shape by)
    {
        KernelArgumentNullException.ThrowIfNull(faces);
        MakerOutcome.NotNull(shape, nameof(shape));
        MakerOutcome.NotNull(by, nameof(by));
        Face[] all = [.. shape.AllFaces()];
        var chosen = new List<Face>();
        foreach (Face face in faces)
        {
            Face[] own = [.. all.Where(f => !face.IsDefault && f.IsSame(face))];
            if (own.Length == 0)
            {
                throw new KernelArgumentException("A face isn't one of the shape's.", nameof(faces));
            }
            if (!chosen.Any(c => c.IsSame(own[0])))
            {
                chosen.Add(own[0]);
            }
        }
        if (chosen.Count == 0)
        {
            throw new KernelArgumentException("There are no faces.", nameof(faces));
        }
        bool curves = by.AllFaces().Length == 0;
        Edge[] lines = curves ? [.. by.AllEdges().Where(static e => !e.IsDegenerate && e.TryGetCurve(out _, out _))] : [];
        if (curves && lines.Length == 0)
        {
            throw new KernelArgumentException("The shape to split by has neither faces nor curves.", nameof(by));
        }
        // Curves beside the faces to split by, on none of them
        Edge[] free = curves ? [] : [.. by.AllEdges().Where(static e => !e.IsDegenerate && e.TryGetCurve(out _, out _)).Except(by.AllFaces().SelectMany(static f => f.AllEdges()), ShapeComparer<Edge>.Same)];
        return InexactFits.Watched(() => Split(shape, all, chosen, by, [.. lines.Concat(free).SelectMany(Uncrossed)], curves));
    }

    private static Result<ShapeWithHistory<Shape>> Split(Shape shape, Face[] all, List<Face> chosen, Shape by, Edge[] lines, bool curves)
    {
        // What of the cut lies on the faces given, those alone: the cut may go on over their neighbors
        Shape[] on = [Compound.Create(chosen.Select(static f => (Shape)f))];
        Face[] tools = curves ? [] : [.. by.AllFaces()];
        // Curves are met apart from faces, which would hide those lying in a face that touches a given one. Nothing in common is the Booleans'
        // failure, and here a cut that doesn't reach
        Edge[] crossings = [], drawn = [];
        bool touching = false;
        if (tools.Length > 0)
        {
            Result<ShapeWithHistory<Shape>> section = BooleanOperations.Section(on, [lines.Length > 0 ? Compound.Create(tools.Select(static f => (Shape)f)) : by], Apart);
            if (!section.TryGetValue(out ShapeWithHistory<Shape>? met) && section.Error?.Code != BooleanDiagnostics.EmptyResult)
            {
                return section;
            }
            crossings = Curves(met);
            touching |= met?.Shape.AllVertices().Length > 0;
        }
        if (lines.Length > 0)
        {
            Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([.. lines.Select(static e => (Shape)e)], on, Apart);
            if (!common.TryGetValue(out ShapeWithHistory<Shape>? met) && common.Error?.Code != BooleanDiagnostics.EmptyResult)
            {
                return common;
            }
            drawn = Curves(met);
            touching |= met?.Shape.AllVertices().Length > 0;
        }
        var places = chosen.Select(static f => new Place(f)).ToArray();
        var cut = new List<(Edge Edge, List<int> Faces)>();
        var along = new List<Edge>();
        var onSeams = new List<Edge>();
        BoundingBox[] boxes = [.. tools.Select(static t => t.BoundsOrThrow(optimal: false).Enlarged(1e-5))];
        foreach ((Edge edge, bool crossing) in crossings.Select(static e => (e, true)).Concat(drawn.Select(static e => (e, false))))
        {
            int[] near = [.. Enumerable.Range(0, places.Length).Where(i => places[i].IsNear(edge))];
            List<int> inside = [.. near.Where(i => places[i].HoldsInside(edge))];
            List<int> seamed = inside.Count > 0 ? [] : [.. near.Where(i => places[i].HasOnSeam(edge))];
            if (inside.Count + seamed.Count > 0 && crossing && OnlyTouches(edge, chosen[inside.Count > 0 ? inside[0] : seamed[0]], tools, boxes))
            {
                touching = true;
                continue;
            }
            if (inside.Count + seamed.Count > 0 && crossing
                && Grazed(edge, chosen[inside.Count > 0 ? inside[0] : seamed[0]], tools, boxes) is { } graze)
            {
                return Refused($"The face can't be split so: what splits it also touches it, or all but does, at {Text(graze)}, on the way of a crossing, and which way the crossing goes from there "
                               + "can't be told. Move one of them a little, so that they cross there or stay clear.", [.. chosen, by]);
            }
            if (inside.Count > 0)
            {
                cut.Add((edge, inside));
            }
            else if (seamed.Count > 0)
            {
                cut.Add((edge, seamed));
                onSeams.Add(edge);
            }
            else if (chosen.Any(f => f.AllEdges().Any(e => !e.IsDegenerate && new[] { 0.25, 0.5, 0.75 }.All(t => DistanceTo(e, PointAt(edge, t)) <= 1e-5 + e.Tolerance + edge.Tolerance))))
            {
                along.Add(edge);
            }
            else if (!crossing || near.Length > 0)
            {
                // Of a crossing that is on neither the inside nor the edges of a face there is no saying what it does
                return Refused($"The face can't be split so: whether the crossing at {Text(Middle(edge))} is inside it or along its edge can't be told.", [.. chosen, by, edge]);
            }
        }
        if (cut.Count == 0)
        {
            return Refused(WhyNothing(chosen, by, tools.Length > 0 ? [] : lines, along, touching), [.. chosen, by]);
        }
        if (lines.Length > 0 && Astray(lines, all, chosen, places) is { } astray)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(astray);
        }

        double given = tools.Select(static t => t.Tolerance).Concat(lines.Select(static l => l.Tolerance)).Max();
        if (cut.FirstOrDefault(c => IsRough(c.Edge, given, chosen[c.Faces[0]])) is { Edge.IsDefault: false } rough)
        {
            return Rough(rough.Edge, rough.Edge.Tolerance, rough.Faces);
        }
        if (tools.Length > 0 && Lost(chosen, places, tools, crossings) is { } lost)
        {
            return Refused($"The face can't be split so: what splits it crosses it at {Text(lost)}, and that part of the crossing wasn't found, so the pieces would be wrong. "
                           + "Split it in two steps, by smaller faces, or by curves drawn on it.", [.. chosen, by]);
        }

        Result<ShapeWithHistory<Shape>> splitting = Apiece(shape, chosen, cut, onSeams);
        if (!splitting.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            return splitting;
        }
        var warnings = new List<Diagnostic>(splitting.Diagnostics);
        foreach ((Edge edge, List<int> holders) in cut)
        {
            if (built.History.Modified(edge).Select(static e => e.As<Edge>()).FirstOrDefault(e => IsRough(e, given, chosen[holders[0]])) is { IsDefault: false } image)
            {
                return Rough(edge, image.Tolerance, holders);
            }
        }

        // Pieces that meet along a seam the cut doesn't cover are one piece
        List<Edge> joints = Joints(built, chosen, onSeams);
        if (Loose(chosen, places, cut, onSeams, built, joints) is { } loose)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(loose);
        }
        if (joints.Count > 0)
        {
            ShapeWithHistory<Shape>? joined = Joined(built, chosen, joints);
            if (joined is null)
            {
                return Result<ShapeWithHistory<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "The faces couldn't be split: two pieces of a face meet along its surface's seam, where nothing cuts it, and couldn't be joined. "
                    + "The surface closes there without being periodic, or a piece would wind round it more than once."));
            }
            built = joined;
        }

        Diagnostic? problem = Problem(shape, all, chosen, places, cut, onSeams, built, out List<int> whole);
        problem ??= Validity.Problem(built.Shape, "The split shape");
        // Without a solid there is no volume, and the faces' areas have been compared already
        problem ??= shape.AllSolids().Length > 0 ? FeatureVolumes.SplitProblem(shape, built.Shape, "The split shape") : null;
        if (problem is not null)
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, problem, [.. warnings]);
        }
        foreach (int i in whole)
        {
            warnings.Add(Diagnostic.Warning(FeatureDiagnostics.FaceNotSplit,
                $"The face at {At(chosen[i])} wasn't divided, and is as it was: what it was to be split by doesn't reach it, or only touches it at its edges or at a point.")
                .WithShapes([chosen[i]]));
        }
        return Result<ShapeWithHistory<Shape>>.Success(built, [.. warnings]);

        static Edge[] Curves(ShapeWithHistory<Shape>? met) => [.. (met?.Shape.AllEdges() ?? []).Where(static e => !e.IsDegenerate && e.TryGetCurve(out _, out _))];

        Result<ShapeWithHistory<Shape>> Rough(Edge edge, double within, List<int> holders) => Refused(string.Create(CultureInfo.InvariantCulture,
            $"The face at {At(chosen[holders[0]])} can't be split so: the cut at {Text(Middle(edge))} is known only to within {within:G3}, too roughly for the pieces to be right. ")
            + "Split it by smaller faces, or by curves drawn on it more finely.", [.. chosen, by, edge]);
    }

    // The shape split by the cut, each body of it that a cut is on apart from the others. Bodies that only touch share no edge or corner, and
    // splitting one would put the cut in the faces of the other where they lie together
    private static Result<ShapeWithHistory<Shape>> Apiece(Shape shape, List<Face> chosen, List<(Edge Edge, List<int> Faces)> cut, List<Edge> onSeams)
    {
        var units = new List<Shape>();
        Unpack(shape, units);
        // The least unit each is joined to
        int[] body = [.. Enumerable.Range(0, units.Count)];
        var corners = new Dictionary<Shape, int>(ShapeComparer.Same);
        for (int i = 0; i < units.Count; i++)
        {
            foreach (Vertex corner in units[i].AllVertices())
            {
                if (!corners.TryAdd(corner, i) && body[corners[corner]] != body[i])
                {
                    (int one, int other) = (Math.Min(body[corners[corner]], body[i]), Math.Max(body[corners[corner]], body[i]));
                    body = [.. body.Select(k => k == other ? one : k)];
                }
            }
        }
        if (body.All(static k => k == 0))
        {
            return BooleanOperations.Split([shape], [.. cut.Select(static c => (Shape)c.Edge)], Apart);
        }
        int[] bodyOf = [.. chosen.Select(f => body[units.FindIndex(u => u.AllFaces().Any(o => o.IsSame(f)))])];
        // A cut on two bodies is a cut of each
        for (int k = cut.Count - 1; k >= 0; k--)
        {
            (Edge edge, List<int> faces) = cut[k];
            int[][] apart = [.. faces.GroupBy(i => bodyOf[i]).Select(static g => g.ToArray())];
            cut[k] = (edge, [.. apart[0]]);
            foreach (int[] others in apart.Skip(1))
            {
                Edge copy = FaceLoops.Copied(edge);
                copy.TShape()?.FreezeGraph();
                cut.Add((copy, [.. others]));
                if (onSeams.Contains(edge))
                {
                    onSeams.Add(copy);
                }
            }
        }
        var made = units.Select(static u => (List<Shape>)[u]).ToList();
        ShapeHistory history = ShapeHistory.Empty;
        var said = new List<Diagnostic>();
        foreach (IGrouping<int, Edge> edges in cut.GroupBy(c => bodyOf[c.Faces[0]], static c => c.Edge).ToArray())
        {
            int[] own = [.. Enumerable.Range(0, units.Count).Where(i => body[i] == edges.Key)];
            Result<ShapeWithHistory<Shape>> split = BooleanOperations.Split([own.Length == 1 ? units[own[0]] : Compound.Create(own.Select(i => units[i]))], [.. edges.Select(static e => (Shape)e)], Apart);
            if (!split.TryGetValue(out ShapeWithHistory<Shape>? one))
            {
                return split;
            }
            said.AddRange(split.Diagnostics);
            foreach (int i in own)
            {
                made[i] = [];
            }
            // Each piece in the place of the unit whose face it has
            var results = new List<Shape>();
            Unpack(one.Shape, results);
            var from = new Dictionary<Shape, int>(ShapeComparer.Same);
            foreach (int i in own)
            {
                foreach (Face face in units[i].AllFaces())
                {
                    from.TryAdd(face, i);
                    foreach (Shape image in one.History.Modified(face))
                    {
                        from.TryAdd(image, i);
                    }
                }
            }
            foreach (Shape result in results)
            {
                made[result.AllFaces().Select(f => from.TryGetValue(f, out int i) ? i : own[^1]).DefaultIfEmpty(own[^1]).Min()].Add(result);
            }
            history = history.Then(one.History);
        }
        return Result<ShapeWithHistory<Shape>>.Success(new ShapeWithHistory<Shape>(Compound.Create(made.SelectMany(static m => m)), history), [.. said]);

        static void Unpack(Shape shape, List<Shape> into)
        {
            if (shape.Type != ShapeKind.Compound)
            {
                into.Add(shape);
                return;
            }
            foreach (Shape child in shape.Children)
            {
                Unpack(child, into);
            }
        }
    }

    // Whether a piece of the cut is known too roughly for the size of the face it is in: such a one makes slivers, or pieces that lie on both
    // sides of what splits them
    private static bool IsRough(Edge now, double given, Face face) => now.Tolerance > Math.Max(1e-5, 5e-5 * Size(face)) + 10 * Math.Max(face.Tolerance, given);

    // Every piece of the cut divides the faces it is inside: on its two sides are pieces that no seam joins again. Else why not
    private static Diagnostic? Loose(List<Face> chosen, Place[] places, List<(Edge Edge, List<int> Faces)> cut, List<Edge> onSeams, ShapeWithHistory<Shape> built, List<Edge> joints)
    {
        var present = new HashSet<Shape>(built.Shape.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
        ILookup<int, Edge> cuts = cut.SelectMany(static c => c.Faces.Select(f => (Face: f, c.Edge))).ToLookup(static c => c.Face, static c => c.Edge);
        for (int i = 0; i < chosen.Count; i++)
        {
            if (!cuts.Contains(i))
            {
                continue;
            }
            List<Face> pieces = Pieces(built, chosen[i], present);
            Edge[][] edges = [.. pieces.Select(static p => p.AllEdges().ToArray())];
            // The least of the pieces each is one with
            int[] one = [.. Enumerable.Range(0, pieces.Count)];
            foreach (Edge joint in joints)
            {
                int[] beside = [.. Enumerable.Range(0, pieces.Count).Where(k => edges[k].Any(e => e.IsSame(joint)))];
                int least = beside.Length > 0 ? beside.Min(k => one[k]) : 0;
                int[] joined = [.. beside.Select(k => one[k])];
                one = [.. one.Select(k => joined.Contains(k) ? least : k)];
            }
            foreach (Edge edge in cuts[i])
            {
                IReadOnlyList<Shape> images = built.History.Modified(edge);
                if (onSeams.Contains(edge))
                {
                    // It may have become a piece of the seam it runs along
                    images = [.. SeamPieces(built, chosen[i]).Where(s => DistanceTo(edge, Middle(s)) <= Math.Max(edge.Tolerance, s.Tolerance) + Tolerances.Linear)];
                }
                if (!(images.Count > 0 ? images : [edge]).All(e => Enumerable.Range(0, pieces.Count).Where(k => edges[k].Any(o => o.IsSame(e))).Select(k => one[k]).Distinct().Count() >= 2))
                {
                    return NotDividing(edge, chosen[i], places[i], cut);
                }
            }
        }
        return null;
    }

    // What's wrong with the result, or null; and the faces given that weren't divided
    private static Diagnostic? Problem(Shape shape, Face[] all, List<Face> chosen, Place[] places, List<(Edge Edge, List<int> Faces)> cut,
                                       List<Edge> onSeams, ShapeWithHistory<Shape> built, out List<int> whole)
    {
        whole = [];
        var present = new HashSet<Shape>(ShapeComparer.Same);
        foreach (Face face in built.Shape.AllFaces())
        {
            present.Add(face);
        }
        var pieces = new List<Face>[chosen.Count];
        for (int i = 0; i < chosen.Count; i++)
        {
            pieces[i] = Pieces(built, chosen[i], present);
        }
        // The pieces joined along a seam are still apart along the cut
        if (Loose(chosen, places, cut, onSeams, built, []) is { } loose)
        {
            return Diagnostic.Error(DiagnosticCode.InvalidResult, "The split shape is wrong: pieces that meet along the cut were joined.").WithShapes(loose.Shapes);
        }
        // The pieces are all of their face, and the faces not given are as they were
        foreach (Face face in all)
        {
            int i = chosen.FindIndex(c => c.IsSame(face));
            List<Face> now = i >= 0 ? pieces[i] : Pieces(built, face, present);
            if (now.Count == 1 && now[0].IsSame(face))
            {
                if (i >= 0)
                {
                    whole.Add(i);
                }
                continue;
            }
            if (now.Count == 0 || (i < 0 && now.Count > 1))
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult, now.Count == 0
                    ? $"The split shape is wrong: the face at {At(face)} isn't in it."
                    : $"The split shape is wrong: the face at {At(face)} was divided too, and wasn't to be.").WithShapes([face]);
            }
            if (i >= 0 && now.Count == 1)
            {
                whole.Add(i);
            }
            if (AreaProblem(face, now) is { } wrong)
            {
                return wrong;
            }
        }
        return null;
    }

    private static Diagnostic? AreaProblem(Face face, List<Face> pieces)
    {
        // A free-form face's pieces are measured in its parameters, along their outlines: as sure, and thousands of times quicker
        if (face.TryGetSurface(out Surface? surface) && surface is not ElementarySurface && FaceLoops.ParameterArea(FaceLoops.Forward(face)) is { } all)
        {
            (double Area, double Slack)?[] each = [.. pieces.Select(static p => FaceLoops.ParameterArea(FaceLoops.Forward(p)))];
            if (each.All(static e => e is not null))
            {
                double sum = each.Sum(static e => e!.Value.Area), off = 1e-6 * Math.Abs(all.Area) + all.Slack + each.Sum(static e => e!.Value.Slack);
                if (Math.Abs(sum - all.Area) <= off)
                {
                    return null;
                }
                // An outline whose ends don't quite meet, as an imported one's, measures otherwise once it is moved by a period: the areas decide
            }
        }
        double before = face.IntegrateAreaOrThrow(), after = pieces.Sum(static p => p.IntegrateAreaOrThrow());
        // An area moves by an edge's tolerance along it, and is measured to about a millionth
        double slack = 1e-6 * before + pieces.SelectMany(static p => p.AllEdges()).Where(static e => !e.IsDegenerate).Sum(static e => e.Tolerance * e.ToCurve().Length);
        return Math.Abs(after - before) <= slack ? null : Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
            $"The split shape is wrong: the {(pieces.Count == 1 ? "face" : $"{pieces.Count} pieces of the face")} at {At(face)} measure {after:G9} where it measured {before:G9}.")).WithShapes([face]);
    }

    // What a face became: the faces the history names that are in the result, or itself
    private static List<Face> Pieces(ShapeWithHistory<Shape> built, Face face, HashSet<Shape> present)
    {
        var images = built.History.Modified(face).Where(present.Contains).Distinct(ShapeComparer.Same).Select(static s => s.As<Face>()).ToList();
        return images.Count == 0 && present.Contains(face) ? [face] : images;
    }

    // The seams of the faces split along which two pieces of one of them meet, and nothing given runs
    private static List<Edge> Joints(ShapeWithHistory<Shape> built, List<Face> chosen, List<Edge> along)
    {
        var joints = new List<Edge>();
        HashSet<Shape>? present = null;
        foreach (Face face in chosen)
        {
            List<Edge> seams = SeamPieces(built, face);
            if (seams.Count == 0)
            {
                continue;
            }
            present ??= new HashSet<Shape>(built.Shape.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
            List<Face> pieces = Pieces(built, face, present);
            if (pieces.Count < 2)
            {
                continue;
            }
            foreach (Edge piece in seams)
            {
                Point3D middle = Middle(piece);
                if (pieces.Count(p => p.AllEdges().Any(e => e.IsSame(piece))) == 2
                    && !along.Any(a => DistanceTo(a, middle) <= Math.Max(a.Tolerance, piece.Tolerance) + Tolerances.Linear)
                    && !joints.Any(j => j.IsSame(piece)))
                {
                    joints.Add(piece);
                }
            }
        }
        return joints;
    }

    // A face's seams, as they are in the result
    private static List<Edge> SeamPieces(ShapeWithHistory<Shape> built, Face face) =>
        [.. Seams(face).SelectMany(seam => built.History.Modified(seam) is { Count: > 0 } images ? images.Select(static i => i.As<Edge>()) : [seam])];

    // The edges a face has on both sides, poles aside
    private static Edge[] Seams(Face face)
    {
        Face forward = FaceLoops.Forward(face);
        Edge[] uses = [.. FaceLoops.Loops(forward).SelectMany(w => FaceLoops.Walk(w, forward)).Where(static e => !e.IsDegenerate)];
        return [.. uses.Where(e => uses.Count(o => o.IsSame(e)) > 1).DistinctBy(static e => (Shape)e, ShapeComparer.Same)];
    }

    // The pieces that meet along a joint made one face, and everything else as it is but for those pieces' edges, made anew; or null
    private static ShapeWithHistory<Shape>? Joined(ShapeWithHistory<Shape> built, List<Face> chosen, List<Edge> joints)
    {
        var present = new HashSet<Shape>(built.Shape.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
        var copies = new Dictionary<Shape, Edge>(ShapeComparer.Same);
        var reshape = new ReShape();
        var made = new List<(Face[] From, Face To)>();
        foreach (Face face in chosen)
        {
            List<Face> left = Pieces(built, face, present);
            while (left.Count > 0)
            {
                // All that joints lead to
                var group = new List<Face> { left[0] };
                left.RemoveAt(0);
                for (int k = 0; k < group.Count; k++)
                {
                    Edge[] bounds = [.. group[k].AllEdges().Where(e => joints.Any(j => j.IsSame(e)))];
                    foreach (Face next in left.Where(f => f.AllEdges().Any(e => bounds.Any(b => b.IsSame(e)))).ToArray())
                    {
                        group.Add(next);
                        left.RemoveAll(f => f.IsSame(next));
                    }
                }
                if (group.Count == 1)
                {
                    continue;
                }
                Edge[] between = [.. joints.Where(j => group.Any(f => f.AllEdges().Any(e => e.IsSame(j))))];
                if (FaceLoops.Glued([.. group.Select(FaceLoops.Forward)], between, copies) is not { } one)
                {
                    return null;
                }
                made.Add(([.. group], one));
            }
        }
        foreach ((Shape edge, Edge copy) in copies.Where(static c => !c.Value.IsSame(c.Key)))
        {
            copy.TShape()?.FreezeGraph();
            reshape.Replace(edge.Oriented(Orientation.Forward), copy);
        }
        foreach ((Face[] from, Face to) in made)
        {
            to.TShape()?.FreezeGraph();
            reshape.Replace(FaceLoops.Forward(from[0]), to);
            foreach (Face other in from.Skip(1))
            {
                reshape.Remove(other);
            }
        }
        Shape result = reshape.Apply(built.Shape);

        var entries = new List<ShapeHistoryEntry>();
        var there = new HashSet<Shape>([.. result.AllFaces().Select(static f => (Shape)f), .. result.AllEdges().Select(static e => (Shape)e), .. result.AllVertices().Select(static v => (Shape)v)], ShapeComparer.Same);
        foreach (Shape part in (Shape[])[.. built.Shape.AllFaces().Select(static f => (Shape)f), .. built.Shape.AllEdges().Select(static e => (Shape)e), .. built.Shape.AllVertices().Select(static v => (Shape)v)])
        {
            if (there.Contains(part))
            {
                continue;
            }
            Shape now = made.FirstOrDefault(m => m.From.Any(f => f.IsSame(part))) is { From: not null } joined ? joined.To : copies.TryGetValue(part, out Edge copy) ? copy : reshape.Value(part);
            entries.Add(there.Contains(now) ? new ShapeHistoryEntry(part, ShapeHistoryKind.Modified, [now]) : new ShapeHistoryEntry(part, ShapeHistoryKind.Removed, []));
        }
        return new ShapeWithHistory<Shape>(result, built.History.Then(ShapeHistory.Create([.. entries])));
    }

    // ---- what is a cut ----

    // Whether where faces meet a given one they only touch it or lie in its surface, and no edge of theirs runs there: along it the
    // surfaces have one normal. Their seams aren't edges of theirs
    private static bool OnlyTouches(Edge edge, Face face, Face[] tools, BoundingBox[] boxes)
    {
        Point3D[] points = [PointAt(edge, 0.25), Middle(edge), PointAt(edge, 0.75)];
        double near = edge.Tolerance + Tolerances.Linear;
        bool found = false;
        for (int i = 0; i < tools.Length; i++)
        {
            Face tool = tools[i];
            if (!points.All(boxes[i].Contains) || points.Any(p => DistanceTo(tool, p) > near + tool.Tolerance))
            {
                continue;
            }
            found = true;
            Edge[] seams = Seams(tool);
            if (tool.AllEdges().Any(e => !e.IsDegenerate && !seams.Any(s => s.IsSame(e)) && points.All(p => DistanceTo(e, p) <= near + e.Tolerance)))
            {
                return false;
            }
            foreach (Point3D p in points)
            {
                if (!(Normal(face, p) is { } a && Normal(tool, p) is { } b && a.Cross(b).Magnitude <= 1e-5))
                {
                    return false;
                }
            }
        }
        return found;
    }

    // Where along a crossing, but at its ends, the two surfaces have one normal, if anywhere: the crossing meets itself there or turns
    // back, and a section that made no corner of it took one way of two. Measured on a ball of radius 10 and a post that touches it from
    // inside: where they touch exactly, the section keeps a sine of up to 0.0012 between the normals, and 1e-4 off that, 0.0046
    private static Point3D? Grazed(Edge edge, Face face, Face[] tools, BoundingBox[] boxes)
    {
        const int steps = 32;
        const double least = 3e-3;
        face.TryGetSurface(out Surface? surface);
        double near = edge.Tolerance + Tolerances.Linear;
        for (int i = 0; i < tools.Length; i++)
        {
            Face tool = tools[i];
            tool.TryGetSurface(out Surface? other);
            Point3D[] points = [PointAt(edge, 0.25), Middle(edge), PointAt(edge, 0.75)];
            if ((surface is PlaneSurface && other is PlaneSurface) || !points.All(boxes[i].Contains) || points.Any(p => DistanceTo(tool, p) > near + tool.Tolerance))
            {
                continue;
            }
            // Along the tool's own edge it is that edge that cuts
            Edge[] seams = Seams(tool);
            if (tool.AllEdges().Any(e => !e.IsDegenerate && !seams.Any(s => s.IsSame(e)) && points.All(p => DistanceTo(e, p) <= near + e.Tolerance)))
            {
                continue;
            }
            var (mine, its) = (new Follower(face), new Follower(tool));
            double Sine(double part)
            {
                Point3D p = PointAt(edge, part);
                return mine.Normal(p) is { } a && its.Normal(p) is { } b ? a.Cross(b).Magnitude : 1;
            }
            double[] sines = [.. Enumerable.Range(0, steps + 1).Select(k => Sine((double)k / steps))];
            for (int k = 1; k < steps; k++)
            {
                if (sines[k] > 0.5 || sines[k] > sines[k - 1] || sines[k] > sines[k + 1])
                {
                    continue;
                }
                double low = (k - 1.0) / steps, high = (k + 1.0) / steps;
                for (int n = 0; n < 40; n++)
                {
                    double third = (high - low) / 3;
                    (low, high) = Sine(low + third) < Sine(high - third) ? (low, high - third) : (low + third, high);
                }
                double at = (low + high) / 2;
                Point3D found = PointAt(edge, at);
                if (Sine(at) < least && !edge.AllVertices().Any(v => v.Point.DistanceTo(found) <= v.Tolerance + near))
                {
                    return found;
                }
            }
        }
        return null;
    }

    private static Vector3D? Normal(Face face, Point3D point)
    {
        (Point2D at, double gap) = face.ParametersOf(point);
        face.TryGetSurface(out Surface? surface);
        return gap <= 1e-3 + face.Tolerance ? NormalAt(surface!, at) : null;
    }

    private static Vector3D? NormalAt(Surface surface, Point2D at)
    {
        SurfaceDerivatives d = surface.Derivatives(at.X, at.Y, 1);
        Vector3D normal = d.DerivativeU.Cross(d.DerivativeV);
        return normal.Magnitude > 1e-12 * d.DerivativeU.Magnitude * d.DerivativeV.Magnitude && normal.Magnitude > 0 ? normal / normal.Magnitude : null;
    }

    // A face's normals at points of it one near the next: on a free-form surface each is found from the last, not over the whole surface
    private sealed class Follower(Face face)
    {
        private readonly Surface _surface = face.TryGetSurface(out Surface? surface) ? surface! : throw new InvalidOperationException("The face has no surface.");
        private Point2D? _last;

        internal Vector3D? Normal(Point3D point)
        {
            if (_last is { } last && _surface is not ElementarySurface && Near(last, point) is { } found)
            {
                _last = found;
                return NormalAt(_surface, found);
            }
            (Point2D at, double gap) = face.ParametersOf(point);
            if (gap > 1e-3 + face.Tolerance)
            {
                return null;
            }
            _last = at;
            return NormalAt(_surface, at);
        }

        // Gauss and Newton's steps from a place near by; null where they don't come to the point
        private Point2D? Near(Point2D at, Point3D point)
        {
            for (int n = 0; n < 12; n++)
            {
                Vector3D gap = point - _surface.Evaluate(at.X, at.Y);
                SurfaceDerivatives d = _surface.Derivatives(at.X, at.Y, 1);
                double a = d.DerivativeU.Dot(d.DerivativeU), b = d.DerivativeU.Dot(d.DerivativeV), c = d.DerivativeV.Dot(d.DerivativeV), det = a * c - b * b;
                if (!(det > 1e-20 * a * c))
                {
                    return null;
                }
                double p = d.DerivativeU.Dot(gap), q = d.DerivativeV.Dot(gap);
                var step = new Vector2D((p * c - q * b) / det, (q * a - p * b) / det);
                at += step;
                if (!_surface.Bounds.U.Contains(at.X) || !_surface.Bounds.V.Contains(at.Y))
                {
                    return null;
                }
                if (Math.Sqrt(step.X * step.X * a + step.Y * step.Y * c) < 1e-9)
                {
                    return gap.Magnitude < 1e-4 ? at : null;
                }
            }
            return null;
        }
    }

    // ---- crossings the section lost ----

    // Which side of an elementary surface a point is, and how far off it near by; null of any other surface
    private static Func<Point3D, double>? Side(Surface surface)
    {
        if (surface is not ElementarySurface round)
        {
            return null;
        }
        Point3D origin = round.Origin;
        Vector3D axis = round.Axis.Direction.ToVector();
        double Along(Point3D p) => (p - origin).Dot(axis);
        double Off(Point3D p) => (p - origin).Cross(axis).Magnitude;
        switch (round)
        {
            case PlaneSurface:
                return Along;
            case CylindricalSurface cylinder:
                return p => Off(p) - cylinder.Radius;
            case SphericalSurface sphere:
                return p => p.DistanceTo(origin) - sphere.Radius;
            case ConicalSurface cone:
                double tan = Math.Tan(cone.SemiAngle.Radians), cos = Math.Cos(cone.SemiAngle.Radians);
                return p => (Off(p) - Math.Abs(cone.ReferenceRadius + Along(p) * tan)) * cos;
            case ToroidalSurface torus:
                return p => Math.Sqrt(Math.Pow(Off(p) - torus.MajorRadius, 2) + Math.Pow(Along(p), 2)) - torus.MinorRadius;
            default:
                return null;
        }
    }

    // Where a free-form face goes through a plane or round one, looked for on a grid of the free-form one, and none of the crossings found
    // runs: a section of such faces starts from meshes of them, and can miss a loop whole. The grid is a 64th of the smaller face's size;
    // a loop finer than that isn't seen
    private static Point3D? Lost(List<Face> chosen, Place[] places, Face[] tools, Edge[] found)
    {
        BoundingBox[] boxes = [.. tools.Select(static t => t.BoundsOrThrow(optimal: false).Enlarged(1e-5))];
        Track[]? lines = null;
        var grids = new Dictionary<Shape, Grid>(ShapeComparer.Same);
        for (int i = 0; i < chosen.Count; i++)
        {
            chosen[i].TryGetSurface(out Surface? own);
            for (int j = 0; j < tools.Length; j++)
            {
                tools[j].TryGetSurface(out Surface? other);
                bool mine = own is not ElementarySurface;
                if (mine == other is not ElementarySurface || !places[i].IsNear(boxes[j]) || Side(mine ? other! : own!) is not { } side)
                {
                    continue;
                }
                lines ??= [.. found.Select(static e => new Track(e))];
                (Face free, Face plain) = mine ? (chosen[i], tools[j]) : (tools[j], chosen[i]);
                if (!grids.TryGetValue(free, out Grid? grid))
                {
                    grids[free] = grid = new Grid(free);
                }
                double cell = Math.Min(Size(free), Size(plain)) / 64;
                // As near as a crossing at a small angle is known, and no more than a part of a cell
                double near = Math.Max(2e-6, Math.Min(1e-3, cell / 4));
                FaceParameterClassifier? inside = null;
                foreach ((Point2D at, Point3D p) in grid.Changes(side, mine ? boxes[j] : plain.BoundsOrThrow(optimal: false).Enlarged(1e-5), cell))
                {
                    if (lines.Any(l => l.Has(p, Math.Max(near, Math.Min(20 * l.Edge.Tolerance, cell / 2)))))
                    {
                        continue;
                    }
                    inside ??= free.ParameterClassifier();
                    if (inside.Classify(at).TryGetValue(out Containment where) && where == Containment.In && DistanceTo(plain, p) <= Tolerances.Linear + plain.Tolerance
                        && free.AllEdges().Concat(plain.AllEdges()).All(e => e.IsDegenerate || DistanceTo(e, p) > near)
                        && Normal(free, p) is { } a && Normal(plain, p) is { } b && a.Cross(b).Magnitude > 0.02)
                    {
                        return p;
                    }
                }
            }
        }
        return null;
    }

    private static double Size(Face face) => face.BoundsOrThrow(optimal: false).Size.Magnitude;

    // An edge's samples, in runs with a box round each
    private sealed class Track
    {
        private const int Steps = 256, Run = 16;
        private readonly Point3D[] _points;
        private readonly (BoundingBox Box, double Longest)[] _runs;

        internal Track(Edge edge)
        {
            Edge = edge;
            _points = [.. Enumerable.Range(0, Steps + 1).Select(k => PointAt(edge, k / (double)Steps))];
            _runs = [.. Enumerable.Range(0, Steps / Run).Select(r => (BoundingBox.Of(_points[(r * Run)..((r + 1) * Run + 1)]),
                Enumerable.Range(r * Run, Run).Max(k => _points[k].DistanceTo(_points[k + 1]))))];
        }

        internal Edge Edge { get; }

        // Whether a point is on the edge: asked of every stretch between the samples that could reach it, as the nearest sample needn't
        // be beside the nearest point where the samples are uneven
        internal bool Has(Point3D p, double near)
        {
            for (int r = 0; r < _runs.Length; r++)
            {
                if (!_runs[r].Box.Enlarged(near + _runs[r].Longest).Contains(p))
                {
                    continue;
                }
                for (int k = r * Run + 1; k <= (r + 1) * Run; k++)
                {
                    if (_points[k].DistanceTo(p) > near + 2 * _points[k].DistanceTo(_points[k - 1]))
                    {
                        continue;
                    }
                    double low = (k - 1.0) / Steps, high = (double)k / Steps;
                    for (int n = 0; n < 40; n++)
                    {
                        double third = (high - low) / 3;
                        (low, high) = PointAt(Edge, low + third).DistanceTo(p) < PointAt(Edge, high - third).DistanceTo(p) ? (low, high - third) : (low + third, high);
                    }
                    if (PointAt(Edge, (low + high) / 2).DistanceTo(p) <= near)
                    {
                        return true;
                    }
                }
            }
            return false;
        }
    }

    // A free-form face's surface on a grid of cells no wider than a 64th of the face, broken at its knots
    private sealed class Grid
    {
        private readonly Surface _surface;
        private readonly double[] _us, _vs;
        private readonly Point3D[,] _points;
        private readonly double _width;

        internal Grid(Face face)
        {
            Face forward = FaceLoops.Forward(face);
            forward.TryGetSurface(out Surface? surface);
            _surface = surface!;
            _width = Size(face) / 64;
            Point2D[] outline = [.. FaceLoops.Loops(forward).SelectMany(w => FaceLoops.Walk(w, forward)).SelectMany(e => FaceLoops.Sampled(e, forward, 32) ?? [])];
            if (outline.Length == 0)
            {
                (_us, _vs, _points) = ([], [], new Point3D[0, 0]);
                return;
            }
            (double u0, double u1, double v0, double v1) = (outline.Min(static p => p.X), outline.Max(static p => p.X), outline.Min(static p => p.Y), outline.Max(static p => p.Y));
            (_us, _vs) = (Lines(true, u0, u1, v0, v1), Lines(false, v0, v1, u0, u1));
            _points = new Point3D[_us.Length, _vs.Length];
            for (int i = 0; i < _us.Length; i++)
            {
                for (int j = 0; j < _vs.Length; j++)
                {
                    _points[i, j] = _surface.Evaluate(_us[i], _vs[j]);
                }
            }
        }

        // The grid's lines one way: no more than a cell apart anywhere in space, however the parameters run
        private double[] Lines(bool inU, double from, double to, double low, double high)
        {
            const int across = 32, most = 1024;
            List<double> spans = [from, .. Knots(_surface, inU).Where(k => k > from && k < to).Order(), to];
            if (spans.Count < 32)
            {
                int each = 32 / (spans.Count - 1) + 1;
                spans = [from, .. Enumerable.Range(1, spans.Count - 1).SelectMany(s => Enumerable.Range(1, each).Select(m => spans[s - 1] + (spans[s] - spans[s - 1]) * m / each))];
            }
            var lines = new List<double> { from };
            for (int k = 1; k < spans.Count; k++)
            {
                double a = spans[k - 1], b = spans[k];
                double longest = Enumerable.Range(0, across + 1).Max(n =>
                {
                    double other = low + (high - low) * n / across, length = 0;
                    Point3D before = On(a, other);
                    for (int m = 1; m <= 4; m++)
                    {
                        Point3D here = On(a + (b - a) * m / 4, other);
                        length += here.DistanceTo(before);
                        before = here;
                    }
                    return length;
                });
                int parts = Math.Clamp((int)Math.Ceiling(longest / _width), 1, Math.Max(1, most / spans.Count));
                lines.AddRange(Enumerable.Range(1, parts).Select(m => a + (b - a) * m / parts));
            }
            return [.. lines];

            Point3D On(double along, double other) => inU ? _surface.Evaluate(along, other) : _surface.Evaluate(other, along);
        }

        // Where a surface's pieces begin and end
        private static IEnumerable<double> Knots(Surface surface, bool inU) => surface switch
        {
            BSplineSurface spline => inU ? spline.UKnots : spline.VKnots,
            ExtrusionSurface drawn when inU => Knots(drawn.BasisCurve),
            RevolutionSurface turned when !inU => Knots(turned.BasisCurve),
            OffsetSurface off => Knots(off.BasisSurface, inU),
            TrimmedSurface part => Knots(part.BasisSurface, inU),
            _ => [],
        };

        private static IEnumerable<double> Knots(Curve3D curve) => curve switch
        {
            // A periodic one's come again each period; a face runs over no more than two
            BSplineCurve3D { IsPeriodic: true } spline => Enumerable.Range(-2, 5).SelectMany(turn => spline.Knots.Select(k => k + turn * spline.Period)).Distinct(),
            BSplineCurve3D spline => spline.Knots,
            OffsetCurve3D off => Knots(off.BasisCurve),
            TrimmedCurve3D part => Knots(part.BasisCurve),
            _ => [],
        };

        // Where the surface changes side near a box, between neighbors no more than a cell apart
        internal IEnumerable<(Point2D At, Point3D Point)> Changes(Func<Point3D, double> side, BoundingBox box, double cell)
        {
            int parts = Math.Clamp((int)Math.Ceiling(_width / cell - 1e-9), 1, 64);
            var sides = new double[parts + 1, parts + 1];
            var places = new Point2D[parts + 1, parts + 1];
            for (int i = 0; i + 1 < _us.Length; i++)
            {
                for (int j = 0; j + 1 < _vs.Length; j++)
                {
                    Point3D[] corners = [_points[i, j], _points[i + 1, j], _points[i, j + 1], _points[i + 1, j + 1]];
                    BoundingBox round = BoundingBox.Of(corners);
                    if (!round.Enlarged(round.Size.Magnitude / 2).Intersects(box))
                    {
                        continue;
                    }
                    for (int m = 0; m <= parts; m++)
                    {
                        for (int n = 0; n <= parts; n++)
                        {
                            places[m, n] = new Point2D(_us[i] + (_us[i + 1] - _us[i]) * m / parts, _vs[j] + (_vs[j + 1] - _vs[j]) * n / parts);
                            sides[m, n] = m % parts == 0 && n % parts == 0 ? side(corners[(m > 0 ? 1 : 0) + (n > 0 ? 2 : 0)]) : At(places[m, n]);
                            if (m > 0 && sides[m, n] > 0 != sides[m - 1, n] > 0)
                            {
                                yield return Between(places[m - 1, n], places[m, n], sides[m - 1, n] > 0);
                            }
                            if (n > 0 && sides[m, n] > 0 != sides[m, n - 1] > 0)
                            {
                                yield return Between(places[m, n - 1], places[m, n], sides[m, n - 1] > 0);
                            }
                        }
                    }
                }
            }

            double At(Point2D p) => side(_surface.Evaluate(p.X, p.Y));

            (Point2D, Point3D) Between(Point2D low, Point2D high, bool above)
            {
                for (int n = 0; n < 40; n++)
                {
                    Point2D middle = low + (high - low) / 2;
                    (low, high) = At(middle) > 0 == above ? (middle, high) : (low, middle);
                }
                return (low, _surface.Evaluate(low.X, low.Y));
            }
        }
    }

    // A curve that passes over a given face without lying on it, nor on another face of the shape: not a cut, and not left out
    private static Diagnostic? Astray(Edge[] lines, Face[] all, List<Face> chosen, Place[] places)
    {
        double least = chosen.Min(Size);
        foreach (Edge line in lines)
        {
            double near = Tolerances.Linear + line.Tolerance;
            // No more than a 64th of the smallest face apart
            int steps = (int)Math.Clamp(Math.Ceiling(line.ToCurve().Length / least * 64), 16, 4096);
            for (int k = 0; k <= steps; k++)
            {
                Point3D p = PointAt(line, (double)k / steps);
                int over = Array.FindIndex(places, place => place.Passes(p, near));
                if (over >= 0 && !all.Any(f => DistanceTo(f, p) <= near + f.Tolerance))
                {
                    return Diagnostic.Error(FeatureDiagnostics.NotSplit, string.Create(CultureInfo.InvariantCulture,
                        $"The face at {At(chosen[over])} can't be split so: a curve given to split by passes over it without lying on it, being {DistanceTo(chosen[over], p):G4} away at {Text(p)}. {OwnCurve}; a curve off the face can be projected onto it first, to within 1e-6."))
                        .WithShapes([chosen[over], line]);
                }
            }
        }
        return null;
    }

    // A curve that crosses itself, in pieces that don't, so that it is cut where it does; any other as it is
    private static IEnumerable<Edge> Uncrossed(Edge edge)
    {
        if (!edge.TryGetCurve(out Curve3D? curve, out Interval range) || curve is null
            || curve.Kind is CurveKind.Line or CurveKind.Circle or CurveKind.Ellipse or CurveKind.Hyperbola or CurveKind.Parabola)
        {
            return [edge];
        }
        // A piece that turns by less than a right angle can't come back to itself
        int steps = 512;
        double all = 0;
        Vector3D last = curve.Derivative(range.Minimum, 1);
        for (int k = 1; k <= steps; k++)
        {
            Vector3D next = curve.Derivative(range.Minimum + (range.Maximum - range.Minimum) * k / steps, 1);
            if (next.Magnitude >= Tolerances.Linear)
            {
                all += last.Magnitude >= Tolerances.Linear ? last.AngleTo(next).Radians : 0;
                last = next;
            }
        }
        // Many to each of its turns
        steps = Math.Max(steps, (int)Math.Min(1e5, 16 * all));
        var ends = new List<double> { range.Minimum };
        double turned = 0;
        Vector3D? before = null;
        for (int k = 0; k <= steps; k++)
        {
            double t = range.Minimum + (range.Maximum - range.Minimum) * k / steps;
            Vector3D tangent = curve.Derivative(t, 1);
            if (tangent.Magnitude < Tolerances.Linear)
            {
                continue;
            }
            if (before is { } b && (turned += b.AngleTo(tangent).Radians) >= Math.PI / 2 && k < steps)
            {
                ends.Add(t);
                turned = 0;
            }
            before = tangent;
        }
        ends.Add(range.Maximum);
        var pieces = new List<Edge>();
        for (int k = 0; k + 1 < ends.Count; k++)
        {
            if (!Edge.FromCurve(curve, new Interval(ends[k], ends[k + 1])).TryGetValue(out Edge piece))
            {
                return [edge];
            }
            pieces.Add(piece);
        }
        BoundingBox[] boxes = [.. pieces.Select(static p => p.BoundsOrThrow(optimal: false).Enlarged(2 * Tolerances.Linear))];
        bool closed = curve.Evaluate(range.Minimum).DistanceTo(curve.Evaluate(range.Maximum)) <= 2 * edge.Tolerance;
        for (int i = 0; i < pieces.Count; i++)
        {
            for (int j = i + 2; j < pieces.Count; j++)
            {
                if (!(closed && i == 0 && j == pieces.Count - 1) && boxes[i].Intersects(boxes[j]) && pieces[i].Distance(pieces[j]).TryGetValue(out DistanceResult? gap) && gap.Value <= 2 * Tolerances.Linear)
                {
                    return pieces;
                }
            }
        }
        return [edge];
    }

    // ---- why not ----

    private static Diagnostic NotDividing(Edge edge, Face face, Place place, List<(Edge Edge, List<int> Faces)> cut)
    {
        // A loose end: inside the face, where no other piece of the cut goes on
        Interval range = edge.Range;
        edge.TryGetCurve(out Curve3D? curve, out _);
        string why = "it joins edges the face already has without parting it, as a line from its outline to a hole, or one line along a tube, does";
        foreach (double t in (ReadOnlySpan<double>)[range.Minimum, range.Maximum])
        {
            Point3D end = curve!.Evaluate(t);
            bool goesOn = curve.Evaluate(range.Minimum).DistanceTo(curve.Evaluate(range.Maximum)) <= 2 * edge.Tolerance
                          || cut.Any(c => !c.Edge.IsSame(edge) && c.Edge.AllVertices().Any(v => v.Point.DistanceTo(end) <= v.Tolerance + edge.Tolerance));
            if (!goesOn && place.Holds(end))
            {
                why = $"it ends inside the face, at {Text(end)}";
                break;
            }
        }
        return Diagnostic.Error(FeatureDiagnostics.NotSplit,
            $"The face at {At(face)} can't be split so: a piece of what it is to be split by, near {Text(Middle(edge))}, bounds nothing: {why}. "
            + "What splits a face has to run right across it, or close on itself.").WithShapes([face, edge]);
    }

    private static string WhyNothing(List<Face> chosen, Shape by, Edge[] lines, List<Edge> along, bool touches)
    {
        string which = chosen.Count == 1 ? "The face isn't" : $"None of the {chosen.Count} faces is";
        if (along.Count > 0)
        {
            return $"{which} divided: what was given to split by only runs along edges already there.";
        }
        if (lines.Length > 0)
        {
            // How far off the nearest of the faces the curves' points lie, at the most
            double off = lines.Max(line => Enumerable.Range(0, 17).Max(k =>
            {
                line.TryGetCurve(out Curve3D? curve, out Interval range);
                Point3D p = curve!.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 16);
                return chosen.Min(f => DistanceTo(f, p));
            }));
            string reach = touches ? "the curve only touches or crosses it at a point"
                : off <= 1e-6 ? "the curve lies on it, but no part of it was found inside it"
                : string.Create(CultureInfo.InvariantCulture, $"the curve doesn't lie on it, being up to {off:G4} away");
            return $"{which} divided: {reach}. {OwnCurve}; a curve off the face can be projected onto it first, to within 1e-6.";
        }
        double gap = Compound.Create(chosen.Select(static f => (Shape)f)).Distance(by).TryGetValue(out DistanceResult? far) ? far.Value : double.NaN;
        return touches || gap <= Tolerances.Linear
            ? $"{which} divided: the faces to split by touch it, and no crossing of them that divides it was found. They split a face where they cross it, as they stand."
            : string.Create(CultureInfo.InvariantCulture, $"{which} divided: the faces to split by don't reach it, being {gap:G4} away. They aren't extended: make them reach across it.");
    }

    private static Result<ShapeWithHistory<Shape>> Refused(string message, IEnumerable<Shape> shapes) =>
        Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(FeatureDiagnostics.NotSplit, message).WithShapes(shapes));

    // ---- points ----

    private static Point3D Middle(Edge edge) => PointAt(edge, 0.5);

    private static Point3D PointAt(Edge edge, double part)
    {
        edge.TryGetCurve(out Curve3D? curve, out Interval range);
        return curve!.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * part);
    }

    private static double DistanceTo<TShape>(TShape shape, Point3D point) where TShape : struct, IShape<TShape> =>
        shape.Distance(Vertex.VertexAt(point)).TryGetValue(out DistanceResult? found) ? found.Value : double.PositiveInfinity;

    private static string At(Face face) => face.CenterOfArea().TryGetValue(out Point3D p) ? Text(p) : "an unknown place";

    // Where the shape is outside the frame an operation runs in, if any
    private static string Text(Point3D point) => LocalFrame.Said(point, "G6");

    // A face, and whether points are inside it
    private sealed class Place(Face face)
    {
        private readonly Edge[] _seams = Seams(face);
        private readonly FaceParameterClassifier _classifier = face.ParameterClassifier();

        // The face's edges, each with a box that has all points on it
        private readonly (Edge Edge, BoundingBox Box)[] _edges = [.. face.AllEdges().Where(static e => !e.IsDegenerate).Select(static e => (e, e.BoundsOrThrow(optimal: false).Enlarged(e.Tolerance + 1e-6)))];

        private readonly BoundingBox _box = face.BoundsOrThrow(optimal: false).Enlarged(1e-5 + face.Tolerance);

        // Whether the edge's points are where the face is, before anything dearer is asked
        internal bool IsNear(Edge edge) => new[] { 0.25, 0.5, 0.75 }.Any(t => _box.Contains(PointAt(edge, t)));

        internal bool IsNear(BoundingBox other) => _box.Intersects(other);

        // Any of three points inside the face: one of them may be where the edge touches the face's boundary
        internal bool HoldsInside(Edge edge) => Holds(PointAt(edge, 0.5)) || Holds(PointAt(edge, 0.25)) || Holds(PointAt(edge, 0.75));

        // All of three points on one of the face's seams, which are inside it
        internal bool HasOnSeam(Edge edge) => _seams.Any(s => new[] { 0.25, 0.5, 0.75 }.All(t => DistanceTo(s, PointAt(edge, t)) <= s.Tolerance + edge.Tolerance + Tolerances.Linear));

        internal bool Holds(Point3D point)
        {
            (Point2D at, double gap) = face.ParametersOf(point);
            if (gap <= 1e-5 + face.Tolerance)
            {
                return Holds(at, point);
            }
            // On a surface with hills the place found can be on another one than the point's; the distance to the face itself is surer
            return face.TryGetSurface(out Surface? surface) && surface is not ElementarySurface && DistanceTo(face, point) <= 1e-5 + face.Tolerance
                   && !OnEdge(point);
        }

        // Whether a point is off the face by more than a gap, and over the inside of it
        internal bool Passes(Point3D point, double gap)
        {
            (Point2D at, double off) = face.ParametersOf(point);
            face.TryGetSurface(out Surface? surface);
            return off > gap + face.Tolerance && Holds(at, surface!.Evaluate(at.X, at.Y));
        }

        private bool OnEdge(Point3D point) => _edges.Any(e => e.Box.Contains(point) && DistanceTo(e.Edge, point) <= e.Edge.Tolerance);

        private bool Holds(Point2D at, Point3D point)
        {
            return _classifier.Classify(at).TryGetValue(out Containment where) && where == Containment.In
                   // On an edge in space, whatever the parameters' tolerance says
                   && !OnEdge(point);
        }
    }
}
