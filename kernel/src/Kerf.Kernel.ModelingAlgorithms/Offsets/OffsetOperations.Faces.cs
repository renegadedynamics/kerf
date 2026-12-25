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
        /// meet them, and the rest where they were. A round beside a moved face (a cylinder, torus or sphere tangent to it and to
        /// one other face) keeps its radius: it's taken off, the faces moved, and the edge left rounded again. A face that meets a
        /// moved one tangentially and isn't such a round is refused, as is a result that isn't one valid solid, a moved face that
        /// isn't at <paramref name="distance"/> from where it was, a volume the moved faces' areas don't account for, or a round
        /// the fillet can't put back (past both its faces' ends); each says which. A round past one face's end is put back as
        /// the fillet builds it there, with the fillet's warning, <c>fillet.past-face-end</c>. Every face moves the same distance. The shape's other solids, where it has several,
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
                return FacesOffset(solids[0], [.. moved], distance, progress, cancellationToken);
            }

            // A shape of several solids: the one the faces are on moved, the others kept
            Solid[] holding = [.. solids.Where(o => moved.Any(f => o.AllFaces().Any(g => g.IsSame(f))))];
            if (holding.Length != 1)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([FacesRefused(distance, $"the faces are on {holding.Length} of the shape's solids; move the faces of one "
                                                                                       + "solid at a time", moved.Select(static f => (Shape)f))]);
            }
            Result<ShapeWithHistory<Shape>> one = FacesOffset(holding[0], [.. moved], distance, progress, cancellationToken);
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

    // A round beside a moved face: its radius and the faces it's tangent to, the moved one first
    private sealed record FaceRound(Face Face, double Radius, Face One, Face Two);

    private static Diagnostic FacesRefused(double distance, string why, IEnumerable<Shape> shapes) =>
        Diagnostic.Error(OffsetDiagnostics.Failed, $"The faces couldn't be offset by {distance:G6}: {why}.").WithShapes(shapes);

    private static Result<ShapeWithHistory<Shape>> FacesOffset(Shape solid, Face[] faces, double distance, IProgress<double>? progress,
                                                              CancellationToken cancellationToken)
    {
        Result<ShapeWithHistory<Shape>> Refused(string why, IEnumerable<Shape> shapes) =>
            Result<ShapeWithHistory<Shape>>.Failure([FacesRefused(distance, why, shapes)]);

        // 1. The rounds beside the moved faces, and no other face tangent to one; 2. the rounds taken off, the faces moved with
        // mitred joins, checked. Both inside the operation, which watches the approximations reading the faces makes
        var rounds = new List<FaceRound>();
        Result<ShapeWithHistory<Shape>> sharp = EngineOperation.Run<Shape>(range =>
        {
            if (RoundsBeside(solid, faces, rounds) is { } tangent)
            {
                return new EngineOutcome(false, static () => default, Failure: FacesRefused(distance, tangent.Why, [tangent.Face, tangent.Other]));
            }
            return MovedSharp(solid, faces, rounds, distance, range);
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
        Result<ShapeWithHistory<Shape>> rounded = movedSharp.Shape.Fillet(again, FilletOptions.Default, progress, cancellationToken);
        if (!rounded.TryGetValue(out ShapeWithHistory<Shape>? done))
        {
            Diagnostic inner = rounded.Error!;
            return Refused($"the rounds beside the moved faces, taken off to move them, couldn't be put back at their radii: {inner.Message.TrimEnd('.')}",
                           inner.Shapes.IsDefaultOrEmpty ? rounds.Select(static r => (Shape)r.Face) : inner.Shapes);
        }
        History history = new(record);
        History filleting = done.History.ToEngine();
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
        System.Collections.Immutable.ImmutableArray<Diagnostic> warned = [.. rounded.Diagnostics.Where(static d => !d.IsError)];
        return EngineOperation.Run<Shape>(_ => new EngineOutcome(true, () => result, history, Valid: true, Warnings: warned),
                                          FacesRefused(distance, "the offset failed", faces.Select(static f => (Shape)f)), progress, cancellationToken);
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
                    if (other.IsSame(face) || faces.Any(f => f.IsSame(other)) || rounds.Any(r => r.Face.IsSame(other)) || !TangentAlong(edge, face, other))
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
    private static EngineOutcome MovedSharp(Shape solid, Face[] faces, List<FaceRound> rounds, double distance, ProgressRange range)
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
            images.Add(ShapeCasts.Face(image[0]));
        }

        var offset = new MakeOffset();
        offset.Initialize(sharp, 0, Precision.Confusion(), OffsetMode.Skin, false, selfInter: false, JoinKind.Intersection);
        foreach (Face image in images)
        {
            offset.SetOffsetOnFace(image, distance);
        }
        offset.MakeOffsetShape(range);
        if (!offset.IsDone)
        {
            return Refused($"OCCT's offset failed ({StatusDiagnostics.ToDiagnostic(offset.Error())?.Message.TrimEnd('.')})", faces.Select(static f => (Shape)f));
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
                return Refused("the moved faces don't close a solid", faces.Select(static f => (Shape)f));
            }
        }
        else
        {
            return Refused("the moved faces don't make one solid", faces.Select(static f => (Shape)f));
        }
        if (Validity.Problem(moved, FacesWhat) is { } invalid)
        {
            return Refused($"the result isn't valid: {invalid.Message.TrimEnd('.')}", faces.Select(static f => (Shape)f));
        }
        History offsetting = MakerOutcome.HistoryOf(new MovedFacesHistory(offset), [sharp]);

        // Each moved face once, on the surface its distance from where it was; and the volume what its areas between give: the
        // solid swept by a face moved along its normal has a volume between its area before and after, times the distance
        double areaBefore = 0, areaAfter = 0;
        var movedFaces = new List<Face>();
        for (int i = 0; i < images.Count; i++)
        {
            IReadOnlyList<Shape> made = Images(offsetting, images[i]);
            Face[] inResult = [.. moved.AllFaces().Where(f => made.Any(m => m.IsSame(f)))];
            if (inResult.Length != 1)
            {
                return Refused("a moved face was closed up or split by its neighbours: the distance is more than fits", [faces[i]]);
            }
            if (Away(images[i], inResult[0], Math.Abs(distance)) is { } off)
            {
                return Refused($"a moved face lies {off:G6} from where it was, not {Math.Abs(distance):G6}", [faces[i]]);
            }
            areaBefore += Kerf.Engine.Measurement.MassPropertiesBuilder.AreaOfFaces(images[i]);
            areaAfter += Kerf.Engine.Measurement.MassPropertiesBuilder.AreaOfFaces(inResult[0]);
            movedFaces.Add(inResult[0]);
        }
        double volumeBefore = MeasureOperations.IntegrateVolumeOrThrow(sharp, FacesPrecise);
        double volumeAfter = MeasureOperations.IntegrateVolumeOrThrow(moved, FacesPrecise);
        double swept = (volumeAfter - volumeBefore) / distance;
        double low = Math.Min(areaBefore, areaAfter), high = Math.Max(areaBefore, areaAfter), slack = 1e-6 * high + 1e-9 * volumeBefore / Math.Abs(distance);
        if (swept < low - slack || swept > high + slack)
        {
            return Refused($"its volume changed by {volumeAfter - volumeBefore:G9}, where the moved faces' areas, {areaBefore:G9} before and {areaAfter:G9} after, "
                           + $"give between {low * distance:G9} and {high * distance:G9}", faces.Select(static f => (Shape)f));
        }

        history.Merge(offsetting, keepsMakers: true);
        Shape built = moved;
        return new EngineOutcome(true, () => built, history, Valid: true);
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

    // How far the moved face's surface is off the distance from the face's own, at 25 points of it; null where it's within a hair
    private static double? Away(Face before, Face after, double distance)
    {
        if (Tool.Surface(before) is not { } original || Tool.Surface(after) is not { } surface)
        {
            return double.NaN;
        }
        BrepTools.UVBounds(after, out double u0, out double u1, out double v0, out double v1);
        double worst = 0;
        for (int i = 0; i < 5; i++)
        {
            for (int j = 0; j < 5; j++)
            {
                Point3D p = surface.Value(u0 + (u1 - u0) * (i + 0.5) / 5, v0 + (v1 - v0) * (j + 0.5) / 5);
                var project = new ProjectPointOnSurface(p, original);
                double at = project.IsDone ? project.LowerDistance() : double.PositiveInfinity;
                worst = Math.Max(worst, Math.Abs(at - distance));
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
