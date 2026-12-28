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
        return InexactFits.Watched(() => Split(shape, all, chosen, by, [.. lines.SelectMany(Uncrossed)]));
    }

    private static Result<ShapeWithHistory<Shape>> Split(Shape shape, Face[] all, List<Face> chosen, Shape by, Edge[] lines)
    {
        // What of the cut lies on the faces given, those alone: the cut may go on over their neighbors
        Shape[] on = [Compound.Create(chosen.Select(static f => (Shape)f))];
        Result<ShapeWithHistory<Shape>> meeting = lines.Length > 0
            ? BooleanOperations.Intersect([.. lines.Select(static e => (Shape)e)], on, Apart)
            : BooleanOperations.Section(on, [by], Apart);
        // Nothing in common is the Booleans' failure, and here a cut that doesn't reach
        if (!meeting.TryGetValue(out ShapeWithHistory<Shape>? met) && meeting.Error?.Code != BooleanDiagnostics.EmptyResult)
        {
            return meeting;
        }
        var places = chosen.Select(static f => new Place(f)).ToArray();
        var cut = new List<(Edge Edge, List<int> Faces)>();
        var along = new List<Edge>();
        var onSeams = new List<Edge>();
        Face[] tools = lines.Length > 0 ? [] : [.. by.AllFaces()];
        BoundingBox[] boxes = [.. tools.Select(static t => t.BoundsOrThrow(optimal: false).Enlarged(1e-5))];
        bool touching = false;
        foreach (Edge edge in met?.Shape.AllEdges() ?? [])
        {
            if (edge.IsDegenerate || !edge.TryGetCurve(out _, out _))
            {
                continue;
            }
            List<int> inside = [.. Enumerable.Range(0, places.Length).Where(i => places[i].HoldsInside(edge))];
            List<int> seamed = inside.Count > 0 ? [] : [.. Enumerable.Range(0, places.Length).Where(i => places[i].HasOnSeam(edge))];
            if (inside.Count + seamed.Count > 0 && tools.Length > 0 && OnlyTouches(edge, chosen[inside.Count > 0 ? inside[0] : seamed[0]], tools, boxes))
            {
                touching = true;
                continue;
            }
            if (inside.Count + seamed.Count > 0 && tools.Length > 0
                && Grazed(edge, chosen[inside.Count > 0 ? inside[0] : seamed[0]], tools, boxes) is { } graze)
            {
                return Refused($"The face can't be split so: what splits it also touches it at {Text(graze)}, on the way of a crossing, and which way the crossing goes from there "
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
            else
            {
                along.Add(edge);
            }
        }
        if (cut.Count == 0)
        {
            return Refused(WhyNothing(chosen, by, lines, along, touching || met?.Shape.AllVertices().Length > 0), [.. chosen, by]);
        }
        if (lines.Length > 0 && Astray(lines, all, chosen, places) is { } astray)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(astray);
        }

        Result<ShapeWithHistory<Shape>> splitting = BooleanOperations.Split([shape], [.. cut.Select(static c => (Shape)c.Edge)], Apart);
        if (!splitting.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            return splitting;
        }
        var warnings = new List<Diagnostic>(splitting.Diagnostics);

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
        problem ??= Validity.Problem(built.Shape, "The split shape") ?? FeatureVolumes.SplitProblem(shape, built.Shape, "The split shape");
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
    }

    // Every piece of the cut divides the faces it is inside: on its two sides are pieces that no seam joins again. Else why not
    private static Diagnostic? Loose(List<Face> chosen, Place[] places, List<(Edge Edge, List<int> Faces)> cut, List<Edge> onSeams, ShapeWithHistory<Shape> built, List<Edge> joints)
    {
        var present = new HashSet<Shape>(built.Shape.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
        for (int i = 0; i < chosen.Count; i++)
        {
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
            foreach ((Edge edge, List<int> faces) in cut.Where(c => c.Faces.Contains(i)))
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
            double Sine(double part)
            {
                Point3D p = PointAt(edge, part);
                return Normal(face, p) is { } a && Normal(tool, p) is { } b ? a.Cross(b).Magnitude : 1;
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
        (Point2D at, _) = face.ParametersOf(point);
        face.TryGetSurface(out Surface? surface);
        SurfaceDerivatives d = surface!.Derivatives(at.X, at.Y, 1);
        Vector3D normal = d.DerivativeU.Cross(d.DerivativeV);
        return normal.Magnitude > 1e-12 * d.DerivativeU.Magnitude * d.DerivativeV.Magnitude && normal.Magnitude > 0 ? normal / normal.Magnitude : null;
    }

    // A curve that passes over a given face without lying on it, nor on another face of the shape: not a cut, and not left out
    private static Diagnostic? Astray(Edge[] lines, Face[] all, List<Face> chosen, Place[] places)
    {
        foreach (Edge line in lines)
        {
            for (int k = 0; k <= 16; k++)
            {
                Point3D p = PointAt(line, k / 16.0);
                double near = Tolerances.Linear + line.Tolerance;
                int over = Array.FindIndex(places, place => place.Passes(p, near));
                if (over >= 0 && !all.Any(f => DistanceTo(f, p) <= near + f.Tolerance))
                {
                    return Diagnostic.Error(FeatureDiagnostics.NotSplit, string.Create(CultureInfo.InvariantCulture,
                        $"The face at {At(chosen[over])} can't be split so: a curve given to split by passes over it without lying on it, being {DistanceTo(chosen[over], p):G4} away at {Text(p)}. {OwnCurve}; a curve off the face can be projected onto it first."))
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
        const int steps = 512;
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
        bool closed = curve.Evaluate(range.Minimum).DistanceTo(curve.Evaluate(range.Maximum)) <= 2 * edge.Tolerance;
        for (int i = 0; i < pieces.Count; i++)
        {
            for (int j = i + 2; j < pieces.Count; j++)
            {
                if (!(closed && i == 0 && j == pieces.Count - 1) && pieces[i].Distance(pieces[j]).TryGetValue(out DistanceResult? gap) && gap.Value <= 2 * Tolerances.Linear)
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
                : string.Create(CultureInfo.InvariantCulture, $"the curve doesn't lie on it, being up to {off:G4} away");
            return $"{which} divided: {reach}. {OwnCurve}; a curve off the face can be projected onto it first.";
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

        // Any of three points inside the face: one of them may be where the edge touches the face's boundary
        internal bool HoldsInside(Edge edge) => Holds(PointAt(edge, 0.5)) || Holds(PointAt(edge, 0.25)) || Holds(PointAt(edge, 0.75));

        // All of three points on one of the face's seams, which are inside it
        internal bool HasOnSeam(Edge edge) => _seams.Any(s => new[] { 0.25, 0.5, 0.75 }.All(t => DistanceTo(s, PointAt(edge, t)) <= s.Tolerance + edge.Tolerance + Tolerances.Linear));

        internal bool Holds(Point3D point)
        {
            (Point2D at, double gap) = face.ParametersOf(point);
            return gap <= 1e-5 + face.Tolerance && Holds(at, point);
        }

        // Whether a point is off the face by more than a gap, and over the inside of it
        internal bool Passes(Point3D point, double gap)
        {
            (Point2D at, double off) = face.ParametersOf(point);
            face.TryGetSurface(out Surface? surface);
            return off > gap + face.Tolerance && Holds(at, surface!.Evaluate(at.X, at.Y));
        }

        private bool Holds(Point2D at, Point3D point)
        {
            return _classifier.Classify(at).TryGetValue(out Containment where) && where == Containment.In
                   // On an edge in space, whatever the parameters' tolerance says
                   && !face.AllEdges().Any(e => !e.IsDegenerate && DistanceTo(e, point) <= e.Tolerance);
        }
    }
}
