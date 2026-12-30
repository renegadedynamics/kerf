// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Booleans;
using Kerf.Engine.Features;
using Kerf.Engine.Features.Api;
using Kerf.Engine.Features.Draft;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;
using Meeting = Kerf.Offsets.MovedFacesMeet.Meeting;

namespace Kerf.Features;

/// <summary>Where <see cref="FeatureOperations.ExtrudeUntil{TShape}(TShape, Face, Face, Angle, ExtrudeUntilOptions)"/> stops.</summary>
public enum ExtrudeExtent
{
    /// <summary>At <see cref="ExtrudeUntilOptions.Height"/> from the sketch face.</summary>
    Height,

    /// <summary>At <see cref="ExtrudeUntilOptions.Face"/>, a face of the shape.</summary>
    Face,

    /// <summary>At the shape's last face in the direction (OCCT's <c>PerformUntilEnd</c>).</summary>
    End,

    /// <summary>Through the whole shape, both ways (OCCT's <c>PerformThruAll</c>).</summary>
    ThroughAll,
}

/// <summary>How <see cref="FeatureOperations.ExtrudeUntil{TShape}(TShape, Face, Face, Angle, ExtrudeUntilOptions)"/> extrudes (OCCT's <c>BRepFeat_MakeDPrism</c>).</summary>
public sealed record ExtrudeUntilOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>Where it stops.</summary>
    public ExtrudeExtent Until { get; init; } = ExtrudeExtent.End;

    /// <summary>For <see cref="ExtrudeExtent.Height"/>: the height.</summary>
    public double Height { get; init; }

    /// <summary>For <see cref="ExtrudeExtent.Face"/>: the face it stops at.</summary>
    public Face? Face { get; init; }

    /// <summary>Add the extrusion to the shape (a boss), or take it away (a pocket).</summary>
    public bool AddMaterial { get; init; } = true;

    /// <summary>Whether the sketch face is rebuilt with the feature where the profile meets it (OCCT's <c>Modify</c>): true
    /// by default.</summary>
    public bool ModifySketchFace { get; init; } = true;
}

/// <summary>A shape's faces split along edges (<see cref="FeatureOperations.SplitAlong"/>).</summary>
/// <param name="Shape">The shape, its faces split.</param>
/// <param name="History">How its faces became the pieces.</param>
/// <param name="Left">The faces on the left of the splitting edges.</param>
/// <param name="Right">The faces on their right.</param>
public sealed record SplitFacesResult(Shape Shape, ShapeHistory History, ImmutableArray<Face> Left, ImmutableArray<Face> Right);

/// <summary>
/// Features: local edits of a shape (docs/api/offsets-features.md; OCCT's <c>BRepOffsetAPI_DraftAngle</c> and
/// <c>BRepFeat</c>), as static methods and extension members. A failure is the engine's status as a diagnostic
/// (<c>feature.draft-face-failed</c> with the face, <c>feature.no-intersect-u</c>…).
/// </summary>
public static class FeatureOperations
{
    private static readonly Diagnostic Failure = Diagnostic.Error(FeatureDiagnostics.Failed, "The feature couldn't be built.");

    // BRepOffsetAPI_DraftAngle's status in plain words: it was written as OCCT's name ("The draft failed
    // (EdgeRecomputation).", decision 2883). A side of a 10 box drafted 60 degrees about its foot fails at the edge, as
    // its top would cross the opposite side 10 away, 17.3 in
    private static string DraftFailure(DraftErrorStatus status) => status switch
    {
        DraftErrorStatus.FaceRecomputation => "The draft couldn't be built: a drafted face's new surface couldn't be computed.",
        DraftErrorStatus.EdgeRecomputation => "The draft couldn't be built: where a drafted face meets a face beside it, the new edge between them couldn't be "
                                              + "computed. This happens most often when the angle tilts a face so far that it would reach a face of the shape across from it; "
                                              + "a smaller angle, or a neutral plane about which the faces are drafted less far, may build.",
        DraftErrorStatus.VertexRecomputation => "The draft couldn't be built: where drafted faces meet at a corner, the new vertex couldn't be computed, as their new edges "
                                                + "don't meet there.",
        _ => "The draft couldn't be built.",
    };

    // The draft built and checked, and the engine's object, for what it kept
    private static (Result<ShapeWithHistory<Shape>> Made, DraftAngle? Done) Drafted(Shape s, (Face Face, double Angle)[] list, Direction3D pullDirection, Plane3D plane, bool keepsJoints)
    {
        DraftAngle? done = null;
        Result<ShapeWithHistory<Shape>> made = EngineOperation.Run<Shape>(range =>
        {
            var draft = new DraftAngle(s) { KeepsJoints = keepsJoints };
            done = draft;
            foreach ((Face face, double angle) in list)
            {
                draft.Add(face, pullDirection, angle, plane);
                if (!draft.AddDone())
                {
                    return new EngineOutcome(false, static () => default,
                        Failure: Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed, "A face can't be drafted at this angle.").WithShapes(draft.ProblematicShape()));
                }
            }
            return MakerOutcome.Of(draft, range, [s], () => draft.Status() == DraftErrorStatus.NoError
                ? null
                : Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed, DraftFailure(draft.Status())).WithShapes(draft.ProblematicShape()));
        }, Failure, checkedAs: "The draft's result",
            // And by volume, against the region between each drafted face's surface and its new one, the tangent neighbors
            // drafted with those asked counted (decision 3139)
            alsoCheck: result =>
            {
                List<(Face Face, Surface Surface)> drafted = done!.DraftedSurfaces();
                // And, where a drafted face is tangent to one left as it was, that the one left wasn't carried past it (decision 86405)
                return DraftSides.Problem(s, done, drafted) ?? FeatureVolumes.DraftProblem(s, result, drafted);
            });
        return (made, done);
    }

    // The steps the check of one draft for whether it passes through itself may take (decision 88307): OCCT's way takes hundredths of a second
    // and may not be made to take many times as long; what the other way made has taken longer already
    private const long MostCheck = 50000, MostCheckThrough = 100000;

    // What was drafted, unless a face of it now crosses one it isn't beside: a side drafted in past a hole was given with the hole's wall
    // standing out of it, valid to the check of each face by itself (decision 88302). Each solid of a compound by itself. Faces of no solid
    // aren't checked, and are given with a warning if they come near enough to need it; as is what the check can't settle, or not in its work
    private static Result<ShapeWithHistory<Shape>> CrossingNothing(Shape s, (Face Face, double Angle)[] list, Result<ShapeWithHistory<Shape>> made, long most, DraftAngle? by = null, Vector3D? pull = null)
    {
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? done))
        {
            return made;
        }
        return new WorkBudget(most).Within(() =>
        {
            using InexactFits.Scope fits = InexactFits.Watch();
            try
            {
                return Checked(s, list, made, done, by?.DraftedSurfaces() ?? [], pull);
            }
            catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
            {
                return Unsettled(made, "the check failed", []);
            }
        }, why => Unsettled(made, why, []));
    }

    private static Result<ShapeWithHistory<Shape>> Checked(Shape s, (Face Face, double Angle)[] list, Result<ShapeWithHistory<Shape>> made, ShapeWithHistory<Shape> done,
                                                             List<(Face Face, Surface Surface)> turned, Vector3D? pull)
    {
        // First whether a face drafted, or beside one, comes near any it shares no corner with: most drafts end here, for next to nothing
        Solid[] solids = [.. s.AllSolids()], after = [.. done.Shape.AllSolids()];
        // (judged as the other way's is: decision 88309)
        var opened = new List<(Face Face, Point3D At)>();
        var hung = new List<(Face Face, Point3D At)>();
        var unread = new List<(Face Face, Point3D At)>();
        for (int i = 0; solids.Length == after.Length && i < after.Length; i++)
        {
            (Face, Surface)[] own = [.. turned.Where(t => solids[i].AllFaces().Any(f => f.IsSame(t.Face)))];
            if (own.Length > 0 && MovedThrough.Judged(solids[i], after[i], own, pull, opened, hung: hung, unread: unread) is { } ledge)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed, $"The draft couldn't be built: {ledge}.").WithShapes(own.Select(static t => (Shape)t.Item1))]);
            }
        }
        // (a drafted face that went right through its wall: given, and said)
        made = opened.Count + hung.Count + unread.Count == 0 ? made : Result<ShapeWithHistory<Shape>>.Success(made.Value, [.. made.Diagnostics, .. OffsetDiagnostics.Said(opened, f => turned.Any(t => t.Face.IsSame(f)), "A drafted face", hung, unread: unread)]);
        for (int i = 0; i < after.Length; i++)
        {
            Face[] now = [.. after[i].AllFaces()];
            if (Near(list, done, now) is not { } two)
            {
                continue;
            }
            if (solids.Length != after.Length)
            {
                return Unchecked(two);
            }
            // Two that cross and didn't are enough. Any other pair, and how the rest of the faces lie, is told by the whole check
            Face[] own = [.. solids[i].AllFaces()], drafted = [.. list.Select(static p => p.Face).Where(f => own.Any(o => o.IsSame(f)))];
            Face? Was(Face face) => own.FirstOrDefault(o => o.IsSame(face) || done.History.Modified(o).Any(m => m.IsSame(face))) is { IsDefault: false } was ? was : null;
            if (two.Meeting == Meeting.Crossing && Was(two.One) is { } one && Was(two.Two) is { } other && MovedFacesMeet.Between(one, other, quick: true) is Meeting.Apart or Meeting.Touching)
            {
                return Crossed([one, other]);
            }
            switch (MovedFacesMeet.Problem(solids[i], solids[i], drafted, 1, after[i], done.History, Cancellation.Effective(default), limits: false, quick: true))
            {
                case { IsError: true } met:
                    return Crossed(met.Shapes);
                case { } unsure:
                    return Unsettled(made, "two of its faces come too near to tell", unsure.Shapes);
            }
        }
        Face[] loose = [.. done.Shape.AllFaces().Where(f => !after.Any(o => o.AllFaces().Any(g => g.IsSame(f))))];
        return Near(list, done, loose) is { } pair ? Unchecked(pair) : made;

        static Result<ShapeWithHistory<Shape>> Crossed(IEnumerable<Shape> faces) => Result<ShapeWithHistory<Shape>>.Failure([Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed,
            "The draft couldn't be built: at this angle two of the solid's faces, one of them drafted or beside a drafted one, would meet where they didn't.").WithShapes(faces)]);

        Result<ShapeWithHistory<Shape>> Unchecked((Face One, Face Two, Meeting Meeting) pair) => Warned(made,
            "The draft may pass through itself: two of its faces, one of them drafted or beside a drafted one, come together where they share no corner, and only a solid's draft is checked for that.",
            [pair.One, pair.Two]);
    }

    private static Result<ShapeWithHistory<Shape>> Unsettled(Result<ShapeWithHistory<Shape>> made, string why, IEnumerable<Shape> faces) =>
        Warned(made, $"Whether the draft passes through itself couldn't be settled: {why}.", faces);

    private static Result<ShapeWithHistory<Shape>> Warned(Result<ShapeWithHistory<Shape>> made, string what, IEnumerable<Shape> faces) =>
        Result<ShapeWithHistory<Shape>>.Success(made.Value, [.. made.Diagnostics, Diagnostic.Warning(FeatureDiagnostics.Unverified, what).WithShapes(faces)]);

    // Two faces that may meet, with no corner in common, one of them drafted or beside a drafted one: two that cross, if any do
    private static (Face One, Face Two, Meeting Meeting)? Near((Face Face, double Angle)[] list, ShapeWithHistory<Shape> done, Face[] after)
    {
        var corners = new HashSet<Shape>(list.SelectMany(p => done.History.Modified(p.Face).Concat(done.History.Generated(p.Face)).Append(p.Face)).SelectMany(static f => f.AllVertices()).Select(static v => (Shape)v),
                                         ShapeComparer<Shape>.Same);
        bool[] changed = [.. after.Select(f => f.AllVertices().Any(v => corners.Contains(v)))];
        BoundingBox[] boxes = [.. after.Select(MovedFacesMeet.BoxOf)];
        (Face, Face, Meeting)? found = null;
        for (int i = 0; i < after.Length; i++)
        {
            for (int j = 0; changed[i] && j < after.Length; j++)
            {
                if (j == i || changed[j] && j < i || !boxes[i].Intersects(boxes[j]) || MovedFacesMeet.SharesVertex(after[i], after[j]))
                {
                    continue;
                }
                switch (MovedFacesMeet.Between(after[i], after[j], quick: true))
                {
                    case Meeting.Apart:
                        break;
                    case Meeting.Crossing:
                        return (after[i], after[j], Meeting.Crossing);
                    case var meeting:
                        found ??= (after[i], after[j], meeting);
                        break;
                }
            }
        }
        return found;
    }

    // A face on a cone whose surface the neutral plane meets only on the other side of the apex: the plane crosses the cone's axis beyond the apex,
    // as seen from the face. The circle a draft turns the face about is then on the cone's other half, and two cones go through it at the angle
    // asked, one that widens straight from the circle and one that comes to a point of its own between: a pit whose floor is above its cone's apex,
    // drafted about a plane 4 below the apex, came with its floor 4.6 in radius for 1.33 the other way, with nothing said. Refused, having no one
    // answer. A plane through the apex itself, or along the axis, is left to the draft
    private static Face? BeyondApex(IEnumerable<Face> faces, in Plane3D neutral)
    {
        foreach (Face face in faces)
        {
            if (ConeOf(face) is not { } cone)
            {
                continue;
            }
            Point3D apex = cone.Apex;
            var axis = new Vector3D(cone.Axis.Direction);
            // (the face's side of the apex: by its corner furthest from the apex along the axis)
            double side = 0;
            foreach (Vertex corner in face.AllVertices())
            {
                if (new Vector3D(apex, Tool.Pnt(corner)).Dot(axis) is var along && Math.Abs(along) > Math.Abs(side))
                {
                    side = along;
                }
            }
            double across = axis.Dot(new Vector3D(neutral.Axis.Direction)) * Math.Sign(side), from = neutral.SignedDistanceTo(apex);
            if (side != 0 && Math.Abs(across) > 1e-9 && Math.Abs(from) > Tolerances.Linear && -from / across < 0)
            {
                return face;
            }
        }
        return null;
    }

    // What was drafted, unless a drafted round face runs past the point it comes to, on its cone's other half from the circle it was turned about: two
    // solids that touch at the point, given as one (a pin 2 in radius and 20 high drafted 20 degrees about its foot, 446 of volume for the 23
    // of its point), or, where the point lies short of the face's near end, a boss that widens the wrong way; valid and with nothing said (review 6,
    // and in 0.13.1)
    private static Result<ShapeWithHistory<Shape>> ShortOfPoint(Shape s, (Face Face, double Angle)[] list, in Plane3D neutral, Result<ShapeWithHistory<Shape>> made)
    {
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? done))
        {
            return made;
        }
        ConicalSurface[] had = [.. s.AllFaces().Select(ConeOf).OfType<ConicalSurface>()];
        foreach (Face face in done.Shape.AllFaces())
        {
            if (ConeOf(face) is not { } cone)
            {
                continue;
            }
            var axis = new Vector3D(cone.Axis.Direction);
            // (a cone the solid had, or its other half's: not a drafted face)
            if (had.Any(h => h.Apex.DistanceTo(cone.Apex) <= Tolerances.Linear && new Vector3D(h.Axis.Direction).Cross(axis).Magnitude < 1e-9
                             && Math.Abs(Math.Abs(h.SemiAngle.Radians) - Math.Abs(cone.SemiAngle.Radians)) < 1e-9))
            {
                continue;
            }
            double across = axis.Dot(new Vector3D(neutral.Axis.Direction)), from = neutral.SignedDistanceTo(cone.Apex);
            if (Math.Abs(across) < 1e-9 || Math.Abs(from) <= 10 * Tolerances.Linear)
            {
                continue;
            }
            double circle = Math.Sign(-from / across);
            if (face.AllVertices().Any(v => new Vector3D(cone.Apex, Tool.Pnt(v)).Dot(axis) * circle < -10 * Tolerances.Linear))
            {
                return Result<ShapeWithHistory<Shape>>.Failure([Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed,
                    "The draft couldn't be built: at this angle a round face comes to a point before its end. A smaller angle, or a neutral plane nearer that end, may build.")
                    .WithShapes(list.Select(static p => (Shape)p.Face))]);
            }
        }
        return made;
    }

    // The cone a face lies on, if it does
    private static ConicalSurface? ConeOf(Face face)
    {
        Surface? surface = Tool.Surface(face);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface as ConicalSurface;
    }

    // The one solid a shape is, itself or in a compound with nothing else
    private static Solid? OnlySolid(Shape s) => s.AllSolids() is [var solid] && s.AllVertices().Length == solid.AllVertices().Length && s.AllEdges().Length == solid.AllEdges().Length
                                                && s.AllFaces().Length == solid.AllFaces().Length ? solid : null;

    // The draft of a shape's only solid made the other way, or why neither could be
    private static Result<ShapeWithHistory<Shape>> Through(Shape s, Solid solid, (Face Face, double Angle)[] list, Direction3D pullDirection, Plane3D plane, Result<ShapeWithHistory<Shape>> refused)
    {
        var budget = new WorkBudget(MovedThrough.MostWork);
        Result<ShapeWithHistory<Shape>> through = ShortOfPoint(solid, list, plane, DraftedThrough(solid, list, pullDirection, plane, budget));
        string? why = through.Error?.Message;
        through = CrossingNothing(solid, list, through, MostCheckThrough);
        if (!through.TryGetValue(out ShapeWithHistory<Shape>? done))
        {
            Diagnostic error = refused.Error!;
            // (the share of the work allowed, for a caller that tries other angles)
            error = (why is null or "" ? error : error with { Message = $"{error.Message} What the faces turn through couldn't be added or taken away either: {why.TrimEnd('.')}." }).WithValue("work", budget.Share);
            return Result<ShapeWithHistory<Shape>>.Failure([.. refused.Diagnostics.Select(d => d == refused.Error ? error : d)]);
        }
        if (s.Type == ShapeKind.Solid)
        {
            return through;
        }
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        builder.Add(compound, done.Shape);
        Shape together = compound;
        History history = done.History.ToEngine();
        System.Collections.Immutable.ImmutableArray<Diagnostic> warned = [.. through.Diagnostics.Where(static d => !d.IsError)];
        return EngineOperation.Run<Shape>(_ => new EngineOutcome(true, () => together, history, Valid: true, Warnings: warned), Failure);
    }

    // The draft made by what its faces turn through, added or taken away: for one whose solid gains or loses faces, edges or corners (decision 88302)
    private static Result<ShapeWithHistory<Shape>> DraftedThrough(Shape s, (Face Face, double Angle)[] list, Direction3D pullDirection, Plane3D plane, WorkBudget budget)
    {
        List<(Face Face, Surface Surface)> turned = [];
        return EngineOperation.Run<Shape>(_ =>
        {
            var draft = new DraftAngle(s);
            foreach ((Face face, double angle) in list)
            {
                draft.Add(face, pullDirection, angle, plane);
                if (!draft.AddDone())
                {
                    return new EngineOutcome(false, static () => default);
                }
            }
            turned = draft.Turned();
            if (DraftSides.LeavesTangent(s, turned.Select(static t => t.Face)))
            {
                return new EngineOutcome(false, static () => default);
            }
            MovedThrough.Outcome made = MovedThrough.Within(budget, () => MovedThrough.ByCells(s, turned, pull: new Vector3D(pullDirection)));
            return made is { Solid: { } solid, History: { } history }
                ? new EngineOutcome(true, () => solid, history, Warnings: [.. OffsetDiagnostics.Said(made.Opened ?? [], f => turned.Any(t => t.Face.IsSame(f)), "A drafted face", made.Hung, made.Gone, made.Unread)])
                : new EngineOutcome(false, static () => default, Failure: Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed, $"{made.Why}"));
        }, Failure, checkedAs: "The draft's result", alsoCheck: result => FeatureVolumes.DraftProblem(s, result, turned));
    }

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>The shape with <paramref name="faces"/> tilted by <paramref name="angle"/> from
        /// <paramref name="pullDirection"/>, about their intersection with <paramref name="neutralPlane"/>.</summary>
        public Result<ShapeWithHistory<Shape>> Draft(IEnumerable<Face> faces, Direction3D pullDirection, Angle angle, in Plane3D neutralPlane)
            => shape.Draft(faces, pullDirection, angle.Radians, neutralPlane);

        /// <summary>The shape with <paramref name="faces"/> tilted by <paramref name="angle"/> (radians) from
        /// <paramref name="pullDirection"/>, about their intersection with <paramref name="neutralPlane"/>.</summary>
        internal Result<ShapeWithHistory<Shape>> Draft(IEnumerable<Face> faces, Direction3D pullDirection, double angle, in Plane3D neutralPlane)
        {
            KernelArgumentNullException.ThrowIfNull(faces);
            return shape.Draft(faces.Select(f => (f, angle)), pullDirection, neutralPlane);
        }

        /// <summary>
        /// The shape with each face drafted by its own angle from <paramref name="pullDirection"/>, about the line where it
        /// meets <paramref name="neutralPlane"/> (OCCT's <c>BRepOffsetAPI_DraftAngle</c>, a face at a time).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null, or a face isn't one of its faces.</exception>
        public Result<ShapeWithHistory<Shape>> Draft(IEnumerable<(Face Face, Angle Angle)> faces, Direction3D pullDirection, in Plane3D neutralPlane)
        {
            KernelArgumentNullException.ThrowIfNull(faces);
            return shape.Draft(faces.Select(p => (p.Face, p.Angle.Radians)), pullDirection, neutralPlane);
        }

        /// <summary>
        /// The shape with each face drafted by its own angle (radians) from <paramref name="pullDirection"/>, about the line where it
        /// meets <paramref name="neutralPlane"/> (OCCT's <c>BRepOffsetAPI_DraftAngle</c>, a face at a time).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null, or a face isn't one of its faces.</exception>
        internal Result<ShapeWithHistory<Shape>> Draft(IEnumerable<(Face Face, double Angle)> faces, Direction3D pullDirection, in Plane3D neutralPlane)
        {
            KernelArgumentNullException.ThrowIfNull(faces);
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            MakerOutcome.Valid(pullDirection, nameof(pullDirection));
            (Face Face, double Angle)[] list = [.. faces];
            Own(s, list.Select(p => p.Face), nameof(faces));
            if (BeyondApex(list.Select(static p => p.Face), neutralPlane) is { } cone)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed,
                    "The draft couldn't be built: the neutral plane meets the cone of a face to be drafted beyond the cone's apex, on the far side from the face, "
                    + "so there is no one circle to turn the face about. Take a neutral plane that crosses the cone on the face's own side of the apex.").WithShapes([(Shape)cone])]);
            }
            // The joints of sides in bands stay in their planes; where that doesn't build, OCCT's way with them (decision 86407)
            (Result<ShapeWithHistory<Shape>> made, DraftAngle? done) = Drafted(s, list, pullDirection, neutralPlane, keepsJoints: true);
            if (made.IsFailure && done?.HasJoints == true)
            {
                (made, done) = Drafted(s, list, pullDirection, neutralPlane, keepsJoints: false);
            }
            // Where the solid's faces, edges or corners change, or it would pass through itself, by what the faces turn through (decision 88302)
            made = CrossingNothing(s, list, ShortOfPoint(s, list, neutralPlane, made), MostCheck, done, new Vector3D(pullDirection));
            return made.IsSuccess || OnlySolid(s) is not { } solid ? made : Through(s, solid, list, pullDirection, neutralPlane, made);
        }

        /// <summary>The shape with <paramref name="profile"/>, a face on <paramref name="sketchFace"/> (a face of the
        /// shape, or a null face for none), extruded with a taper of <paramref name="taper"/> and added or taken away.</summary>
        public Result<ShapeWithHistory<Shape>> ExtrudeUntil(Face profile, Face sketchFace, Angle taper, ExtrudeUntilOptions options)
            => shape.ExtrudeUntil(profile, sketchFace, taper.Radians, options);

        /// <summary>The shape with <paramref name="profile"/>, a face on <paramref name="sketchFace"/> (a face of the
        /// shape, or a null face for none), extruded with a taper of <paramref name="taper"/> (radians) and added or taken away.</summary>
        internal Result<ShapeWithHistory<Shape>> ExtrudeUntil(Face profile, Face sketchFace, double taper, ExtrudeUntilOptions options)
        {
            KernelArgumentNullException.ThrowIfNull(options);
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            MakerOutcome.NotNull(profile, nameof(profile));
            // A taper within 0.06 degrees of a right angle has no prism to run past the shape, nor a bound on what it covers
            // (lane volchk's review 1, F8)
            if (!(Math.Cos(taper) > 1e-3))
            {
                throw new KernelArgumentOutOfRangeException(nameof(taper), taper,
                    "The taper must be less than a right angle from the profile's normal, by more than 0.06 degrees.");
            }
            // A null sketch face is none: the profile stands on no face of the shape
            if (!sketchFace.IsDefault)
            {
                Own(s, [sketchFace], nameof(sketchFace));
            }
            Face? until = null;
            switch (options.Until)
            {
                case ExtrudeExtent.Height:
                    MakerOutcome.Positive(Math.Abs(options.Height), nameof(options));
                    break;
                case ExtrudeExtent.Face:
                    until = options.Face is { IsDefault: false } f ? f : throw new KernelArgumentException("ExtrudeExtent.Face needs the face.", nameof(options));
                    break;
                case ExtrudeExtent.End or ExtrudeExtent.ThroughAll:
                    break;
                default:
                    throw new KernelArgumentOutOfRangeException(nameof(options), options.Until, "An unknown limit.");
            }
            double? height = options.Until == ExtrudeExtent.Height ? options.Height : null;
            // Inside one scope: the checks after a try (the extrusion's bound of Kerf's own Boolean, its agreement with the
            // common part) bound faces outside the tries' own operations, and a fit kept past its tolerance there is the
            // result's warning, as every public boundary's (decision 2797; A1b-K, the merge of VOLCHK)
            // Once the first try is refused, the tries after it (Kerf's Boolean, made up to seven ways, their common part, the
            // longer prisms) check the same shape, and the first try's prism, at the same points again and again, so the
            // distances their checks search for are kept from then until the last try is done: those of Kerf's Boolean's ways,
            // of the common part's, and of each longer prism's BooleanProblem; the engine's validity check and the extrusion's
            // bound measure none. A right first try keeps nothing (decision 3046)
            KeptDistances.Scope? distances = null;
            return InexactFits.Watched(() =>
            {
                try
                {
                    return Tried();
                }
                finally
                {
                    distances?.Dispose();
                }
            });

            Result<ShapeWithHistory<Shape>> Tried()
            {
                Result<ShapeWithHistory<Shape>> first = default;
                // Where the result is the Boolean of the shape and the prism, and both the engine's and Kerf's own Boolean of the prism
                // fail or are refused, the prism is run again a little further past the shape: which lengths the Booleans go wrong at
                // moves with the length (the hollow sphere's cut through all at (−6, 6), wrong a tenth of its box's diagonal past the
                // box and right at 0.15). Kerf's Boolean is tried with the first length only, as it costs most where it fails. The
                // first try's failure stands if none is right (decision 3139)
                foreach (double margin in (ReadOnlySpan<double>)[0.1, 0.15, 0.3, 0.5])
                {
                    (Result<ShapeWithHistory<Shape>> made, BooleanKind? kind) = Prismed(margin, withBoolean: margin == 0.1);
                    if (made.IsSuccess || kind is null)
                    {
                        return made;
                    }
                    if (margin == 0.1)
                    {
                        first = made;
                    }
                }
                return first;
            }

            // The draft prism run this far past the shape, and, where its result is the Boolean of the shape and the prism and the
            // engine's failed or was refused, Kerf's own Boolean of the same prism, checked as every Boolean is and by the
            // extrusion's bound (decision 3139): the prism's cut of the hollow sphere and of a halved torus took
            // nothing at some places. The Boolean's history is of the shape and the prism. With the Boolean the result is (null
            // for none), for another try
            (Result<ShapeWithHistory<Shape>> Made, BooleanKind? Kind) Prismed(double margin, bool withBoolean)
            {
                MakeDraftPrism? built = null;
                Result<ShapeWithHistory<Shape>> made = EngineOperation.Run<Shape>(_ =>
                {
                    // Through all, to the end and up to a face reach past the shape and the profile wherever they lie (decision 3138)
                    var prism = new MakeDraftPrism(s, profile, sketchFace, taper, options.AddMaterial ? 1 : 0, options.ModifySketchFace)
                    {
                        ReachPastShape = true,
                        ReachMargin = margin,
                    };
                    built = prism;
                    switch (options.Until)
                    {
                        case ExtrudeExtent.Height:
                            prism.Perform(options.Height);
                            break;
                        case ExtrudeExtent.Face:
                            prism.Perform(until!.Value);
                            break;
                        case ExtrudeExtent.End:
                            prism.PerformUntilEnd();
                            break;
                        default:
                            prism.PerformThruAll();
                            break;
                    }
                    return MakerOutcome.Done(prism, [s, profile], () => StatusDiagnostics.ToDiagnostic(prism.CurrentStatusError()));
                }, Failure, checkedAs: options.CheckResult ? "The feature's result" : null,
                    // And by volume, against what the tool covers, and, where the result is the Boolean of the shape and the prism,
                    // as that Boolean's is checked (decision 3139)
                    alsoCheck: result => FeatureVolumes.ExtrusionProblem(s, result, profile, taper, height)
                                         ?? FeatureVolumes.BooleanProblem(s, result, built!.ResultBoolean, built.Prism));
                if (made.IsSuccess || built?.ResultBoolean is not { } kind || built.Prism.IsDefault)
                {
                    return (made, null);
                }
                if (!withBoolean)
                {
                    return (made, kind);
                }
                distances ??= KeptDistances.Keep();
                Shape prismShape = built.Prism;
                Result<ShapeWithHistory<Shape>> again = kind == BooleanKind.Cut
                    ? BooleanOperations.Cut([s], [prismShape])
                    : BooleanOperations.Fuse([s], [prismShape]);
                // A bug met turning the seams or spheres of Kerf's own Boolean or the common that judges it (kerf.engine-fault
                // carrying turning) is the failure given, never read as "the engine's failure stands" (the split lane's review 5,
                // M1); any other failure, a bug met in the Boolean itself too, is read so, as before (review 6, S1)
                if (again.IsFailure && again.Diagnostics.Any(TurnedSeams.IsFault))
                {
                    return (again, kind);
                }
                if (!again.TryGetValue(out ShapeWithHistory<Shape>? remade) || FeatureVolumes.ExtrusionProblem(s, remade.Shape, profile, taper, height) is not null)
                {
                    return (made, kind);
                }
                if (!FeatureVolumes.AgreesWithCommon(s, prismShape, remade.Shape, kind, out Diagnostic? fault))
                {
                    return (fault is null ? made : Result<ShapeWithHistory<Shape>>.Failure(fault), kind);
                }
                // Said, as its history lacks the profile's generated faces (lane volchk's review 1, F5)
                Diagnostic warning = Diagnostic.Warning(FeatureDiagnostics.HistoryIncomplete,
                    "The feature's result was made by Kerf's own Boolean of the shape and its prism, as the engine's was wrong: its "
                    + "history is that Boolean's, and the faces the profile's edges generated aren't in it.");
                return (Result<ShapeWithHistory<Shape>>.Success(remade, [.. again.Diagnostics, warning]), kind);
            }
        }

        /// <summary>The shape with faces split by wires or edges lying on them (OCCT's <c>BRepFeat_SplitShape</c>).</summary>
        public Result<ShapeWithHistory<Shape>> SplitFaces(IEnumerable<(Face Face, Shape Splitter)> splits)
        {
            KernelArgumentNullException.ThrowIfNull(splits);
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            (Face Face, Shape Splitter)[] list = [.. splits];
            Own(s, list.Select(p => p.Face), nameof(splits));
            foreach ((_, Shape splitter) in list)
            {
                MakerOutcome.NotNull(splitter, nameof(splits));
                if (splitter.Type is not (ShapeKind.Wire or ShapeKind.Edge or ShapeKind.Compound))
                {
                    throw new KernelArgumentException($"A splitter must be a wire, an edge or a compound of them, not a {splitter.Type}.", nameof(splits));
                }
            }
            return EngineOperation.Run<Shape>(range =>
            {
                var split = new SplitShape(s);
                foreach ((Face face, Shape splitter) in list)
                {
                    switch (splitter.Type)
                    {
                        case ShapeKind.Wire:
                            split.Add((Wire)splitter, face);
                            break;
                        case ShapeKind.Edge:
                            split.Add((Edge)splitter, face);
                            break;
                        default:
                            split.Add((Compound)splitter, face);
                            break;
                    }
                }
                return MakerOutcome.Of(split, range, [s]);
            }, Failure, checkedAs: "The split shape",
                // Splitting faces changes no volume, nor, for a shape without solids, any area (decision 3139)
                alsoCheck: made => FeatureVolumes.SplitProblem(s, made, "The split shape"));
        }
    }

    /// <summary>
    /// The shape's faces split along <paramref name="edges"/>, each put on the faces it lies on (OCCT's
    /// <c>BRepFeat_SplitShape</c> given them all), with the faces on each side of the splitting edges.
    /// </summary>
    /// <exception cref="ArgumentException">The shape or an edge is null.</exception>
    public static Result<SplitFacesResult> SplitAlong(Shape shape, IEnumerable<Edge> edges)
    {
        KernelArgumentNullException.ThrowIfNull(edges);
        MakerOutcome.NotNull(shape, nameof(shape));
        var sequence = new Kerf.Engine.NCollection_Sequence<Shape>();
        foreach (Edge edge in edges)
        {
            MakerOutcome.NotNull(edge, nameof(edges));
            sequence.Append(edge);
        }
        ImmutableArray<Face> left = [], right = [];
        Result<ShapeWithHistory<Shape>> result = EngineOperation.Run<Shape>(range =>
        {
            var split = new SplitShape(shape);
            split.Add(sequence);
            EngineOutcome outcome = MakerOutcome.Of(split, range, [shape]);
            if (outcome.IsDone)
            {
                left = [.. split.Left().Where(static s => !s.IsDefault).Select(static s => s.As<Face>())];
                right = [.. split.Right().Where(static s => !s.IsDefault).Select(static s => s.As<Face>())];
            }
            return outcome;
        }, Failure, checkedAs: "The split shape", alsoCheck: made => FeatureVolumes.SplitProblem(shape, made, "The split shape"));
        return result.TryGetInvalid(out ShapeWithHistory<Shape>? invalid)
            ? Result<SplitFacesResult>.Invalid(new SplitFacesResult(invalid.Shape, invalid.History, left, right), result.Diagnostics)
            : result.Map(built => new SplitFacesResult(built.Shape, built.History, left, right));
    }

    private static Face[] Own(Shape shape, IEnumerable<Face> faces, string name)
    {
        Face[] list = [.. faces];
        if (list.Length == 0)
        {
            throw new KernelArgumentException("There are no faces.", name);
        }
        var own = shape.AllFaces();
        if (list.Any(f => f.IsDefault || !own.Any(o => o.IsSame(f))))
        {
            throw new KernelArgumentException("A face isn't one of the shape's.", name);
        }
        return list;
    }
}
