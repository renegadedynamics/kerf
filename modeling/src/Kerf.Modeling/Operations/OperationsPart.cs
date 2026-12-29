using System.Globalization;
using Kerf.Construction;
using Kerf.Modeling;

namespace Kerf.Modeling;

public static partial class Operations
{
    // ---- draft ----

    /// <summary>
    /// <paramref name="target"/>, a solid, with a draft of <paramref name="angle"/> applied to the faces about
    /// <paramref name="neutralPlane"/>. A draft spreads over the faces that run smoothly into those given: one side of a box
    /// whose upright corners are rounded takes all four sides with it, through the rounds. Draft first and round after to lean
    /// one alone.
    /// </summary>
    /// <param name="target">The solid.</param>
    /// <param name="faces">The faces to draft: planes, cylinders or cones, or every side of an outline extruded along the neutral
    /// plane's normal, whatever its curves.</param>
    /// <param name="neutralPlane">Where the faces keep their size.</param>
    /// <param name="angle">The angle, between -90° and 90°.</param>
    /// <exception cref="ArgumentException">The target isn't a single solid.</exception>
    /// <returns>
    /// The drafted part, or the failure (<see cref="ModelingDiagnostics.DraftFailed"/>) if the draft can't be made, a face
    /// isn't a plane, cylinder or cone, nor the faces an extruded outline's every side (those faces are its shapes), or <see cref="ModelingDiagnostics.ForeignSelection"/> if a
    /// face isn't the target's own.
    /// </returns>
    public static Result<Part> Draft(IShape target, IEnumerable<Face> faces, Frame3D neutralPlane, Angle angle) =>
        Failures.Try(() => DraftOrThrow(Given(target), faces, neutralPlane, angle.Degrees, target as ModelShape));

    internal static Part DraftOrThrow(Shape target, IEnumerable<Face> faces, Frame3D neutralPlane, double angle, ModelShape? given)
    {
        using var log = HistoryLog.Open();
        log.Bring(given);
        var faceList = faces.ToList();

        // Faces from another copy of the part are a selection's failure, as for a fillet or chamfer
        if (Failures.Foreign(target.Faces().Select(f => (Shape)f), faceList, "face", "to draft") is { } foreign)
            throw foreign;

        GeometryKind[] validGeomTypes = [GeometryKind.Plane, GeometryKind.Cylinder, GeometryKind.Cone];
        var unsupported = faceList.Where(f => !validGeomTypes.Contains(f.GeometryKind)).ToList();
        // An extruded outline's whole side is drafted as the outline, whatever its curves (decision 88303)
        string? why = null;
        if (unsupported.Count > 0 && Math.Abs(angle) < 90 && target.Solids() is [var only]
            && OutlineDraft.Make(only, faceList, neutralPlane, angle, out why) is { } outlined)
            return (Part)new Part([outlined]).MadeBy(ModelHistory.Of([outlined]), CreditRule.Carry, "Draft", trust: TagTrust.Replaces);
        // A face of another kind is the selection's failure, as one the kernel can't draft is, naming the faces (Swarf's request 14)
        if (unsupported.Count > 0)
        {
            var kinds = string.Join(", ", unsupported.Select(f => f.GeometryKind.ToString()).Distinct());
            throw Failures.Expected(ModelingDiagnostics.DraftFailed,
                                    why is not null ? $"The faces to draft are the sides of an extruded outline, but {why}."
                                    : faceList.Count == 1 ? $"The face to draft is a {kinds}: a draft takes planes, cylinders and cones only."
                                    : $"{unsupported.Count} of the {faceList.Count} faces to draft {(unsupported.Count == 1 ? "is" : "are")} of a kind a draft doesn't take ({kinds}): it takes planes, cylinders and cones only.",
                                    shapes: [.. unsupported.Select(f => (Shape)f)]);
        }

        // Check that the faces are of the one Solid
        var parentSolids = target.Solids();
        if (parentSolids.Count != 1)
            throw new LayerArgumentException("Topological parent must be a single Solid");

        if (!(Math.Abs(angle) < 90))
            throw Failures.Expected(ModelingDiagnostics.DraftFailed, $"A draft's angle must be between -90° and 90°; it was {Formatting.Number(angle)}°.");

        // Create the drafted solid
        // A face that can't be drafted is a failure whose first error holds the face
        var newSolid = parentSolids[0].Draft(faceList, neutralPlane, Angle.FromDegrees(angle));

        // Phase 5: in builder mode the drafted solid replaces the builder's part
        return (Part)new Part([newSolid]).MadeBy(ModelHistory.Of([newSolid]), CreditRule.Carry, "Draft", trust: TagTrust.Replaces);
    }

    /// <inheritdoc cref="Draft(IShape, IEnumerable{Face}, Frame3D, Angle)"/>
    public static Result<Part> Draft(IShape target, Face face, Frame3D neutralPlane, Angle angle) => Draft(target, [face], neutralPlane, angle);

    // ---- extrude ----

    /// <summary>
    /// The faces of a face or sketch extruded by <paramref name="amount"/>, its sign giving the direction. Each face is
    /// extruded along its normal, or along <see cref="ModelExtrudeOptions.Direction"/>, which non-planar faces need.
    /// </summary>
    /// <param name="profile">The face or sketch to extrude.</param>
    /// <param name="amount">The distance to extrude; its sign controls the direction.</param>
    /// <param name="options">The direction, the second side, a start offset, tapers, a thin wall and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> is null.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when <paramref name="profile"/> has no faces but
    /// isn't empty (a sketch of points, a curve), carrying what it has; <see cref="ModelingDiagnostics.NotPlanar"/> when a
    /// face isn't planar and no direction is given, carrying those faces (decision 3374); the kernel's
    /// <c>construction.no-volume</c> when the direction given lies in a face's own plane. An empty one gives an empty part. A taper fails
    /// rather than be wrong: <see cref="ModelingDiagnostics.TaperChangesShape"/> past the length at which a face's outline,
    /// moved by the taper, changes shape (that length its <see cref="DiagnosticValue.Bound"/>);
    /// <see cref="ModelingDiagnostics.TaperNotOffset"/> where the kernel can't offset the outline;
    /// <see cref="ModelingDiagnostics.TaperInexact"/> where the solid built can't be confirmed as the taper, carrying it. A
    /// taper built whose sides stray from the taper's beyond the tolerance carries the warning
    /// <see cref="ModelingDiagnostics.TaperApproximate"/>, saying how far; so do the warnings of the steps it took.
    /// </returns>
    public static Result<Part> Extrude(IShape profile, double amount, ModelExtrudeOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => ExtrudeOrThrow(profile.AsShape(), amount, options, [profile]));
    }

    internal static Part ExtrudeOrThrow(Shape toExtrude, double amount, ModelExtrudeOptions? options, IEnumerable<IShape>? given = null)
    {
        // Phase 5: in builder mode the faces default to the pending faces (on their pending planes), and the result is
        // combined with mode
        return options?.Thin is not null ? ExtrudeCore([], amount, null, null, options, given, [toExtrude])
            : ExtrudeCore(FacesToExtrude(toExtrude), amount, null, null, options ?? ModelExtrudeOptions.Default, given);
    }

    // A face's or sketch's faces, which must be some if it isn't empty: a sketch of points would extrude to nothing
    private static ShapeList<Face> FacesToExtrude(Shape toExtrude)
    {
        var faces = toExtrude.Faces();
        if (faces.Count == 0 && !toExtrude.IsEmpty)
            throw Failures.NoFaces("extrude", [toExtrude]);
        return faces;
    }

    /// <summary>The faces of the shapes extruded by <paramref name="amount"/>, as one part.</summary>
    /// <param name="faces">Faces, or shapes whose faces are extruded.</param>
    /// <param name="amount">The distance to extrude; its sign controls the direction.</param>
    /// <param name="options">The direction, the second side, a start offset, tapers, a thin wall and the clean; null for the defaults.</param>
    /// <inheritdoc cref="Extrude(IShape, double, ModelExtrudeOptions?)"/>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
    public static Result<Part> Extrude<T>(IEnumerable<T> faces, double amount, ModelExtrudeOptions? options = null) where T : struct, IShape
    {
        LayerArgumentNullException.ThrowIfNull(faces);
        return Failures.Try(() => ExtrudeShapes(Shapes(faces), amount, null, null, options));
    }

    /// <inheritdoc cref="Extrude{T}(IEnumerable{T}, double, ModelExtrudeOptions?)"/>
    public static Result<Part> Extrude(IEnumerable<IShape> faces, double amount, ModelExtrudeOptions? options = null)
    {
        var given = Listed(faces);
        return Failures.Try(() => ExtrudeShapes(Shapes(given), amount, null, null, options, given));
    }

    // The faces of shapes given in a list: a face itself, as given, and another shape's faces, which it must have unless it's
    // empty, as for one shape
    private static List<Face> FacesOf(IEnumerable<Shape> shapes) =>
        [.. shapes.SelectMany(s => s.TryAs<Face>(out var face) ? [face] : (IEnumerable<Face>)FacesToExtrude(s))];

    internal static Part ExtrudeOrThrow(IEnumerable<Face> toExtrude, double amount, ModelExtrudeOptions? options)
    {
        LayerArgumentNullException.ThrowIfNull(toExtrude);
        return ExtrudeCore([.. toExtrude], amount, null, null, options ?? ModelExtrudeOptions.Default);
    }

    /// <summary>
    /// The faces of a face or sketch extruded up to a face of <paramref name="target"/>: the next or last one along each
    /// face's normal (or <see cref="ModelExtrudeOptions.Direction"/>), or with <see cref="Until.Previous"/> and
    /// <see cref="Until.First"/> the other way. Each part of the face stops at the first (or last) face of the target it meets.
    /// </summary>
    /// <param name="profile">The face or sketch to extrude.</param>
    /// <param name="until">Which face of the target to extrude up to.</param>
    /// <param name="target">The object to extrude up to.</param>
    /// <param name="options">The direction, both ways, a start or end offset, a thin wall and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> or <paramref name="target"/> is null.</exception>
    /// <exception cref="ArgumentException">The target is empty, or a taper is given for a side that ends at it.</exception>
    /// <returns>The part, or a failure: <see cref="ModelingDiagnostics.ExtentNotReached"/> where the target covers only part of the profile, or none
    /// (<see cref="ModelExtrudeOptions.ExtendTarget"/> carries its face on past its edges instead); <see cref="ModelingDiagnostics.NoFaces"/> and
    /// <see cref="ModelingDiagnostics.NotPlanar"/> as for the extrusion by an amount.</returns>
    public static Result<Part> Extrude(IShape profile, Until until, Shape target, ModelExtrudeOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => ExtrudeOrThrow(profile.AsShape(), until, target, options, [profile]));
    }

    internal static Part ExtrudeOrThrow(Shape toExtrude, Until until, Shape target, ModelExtrudeOptions? options, IEnumerable<IShape>? given = null)
    {
        return options?.Thin is not null ? ExtrudeCore([], null, until, target, options, given, [toExtrude])
            : ExtrudeCore(FacesToExtrude(toExtrude), null, until, target, options ?? ModelExtrudeOptions.Default, given);
    }

    /// <summary>The faces of the shapes extruded up to a face of <paramref name="target"/>, as one part.</summary>
    /// <param name="faces">Faces, or shapes whose faces are extruded.</param>
    /// <param name="until">Which face of the target to extrude up to.</param>
    /// <param name="target">The object to extrude up to.</param>
    /// <param name="options">The direction, both ways, a start or end offset, a thin wall and the clean; null for the defaults.</param>
    /// <inheritdoc cref="Extrude(IShape, Until, Shape, ModelExtrudeOptions?)"/>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> or <paramref name="target"/> is null.</exception>
    public static Result<Part> Extrude<T>(IEnumerable<T> faces, Until until, Shape target, ModelExtrudeOptions? options = null) where T : struct, IShape
    {
        LayerArgumentNullException.ThrowIfNull(faces);
        return Failures.Try(() => ExtrudeShapes(Shapes(faces), null, until, target, options));
    }

    /// <inheritdoc cref="Extrude{T}(IEnumerable{T}, Until, Shape, ModelExtrudeOptions?)"/>
    public static Result<Part> Extrude(IEnumerable<IShape> faces, Until until, Shape target, ModelExtrudeOptions? options = null)
    {
        var given = Listed(faces);
        return Failures.Try(() => ExtrudeShapes(Shapes(given), null, until, target, options, given));
    }

    internal static Part ExtrudeOrThrow(IEnumerable<Face> toExtrude, Until until, Shape target, ModelExtrudeOptions? options)
    {
        LayerArgumentNullException.ThrowIfNull(toExtrude);
        return ExtrudeCore([.. toExtrude], null, until, target, options ?? ModelExtrudeOptions.Default);
    }

    // A taper of a quarter turn or more leans the sides flat or past it: its tangent has a period of half a turn, so 180° came
    // out straight and 185° as 5°. And no length has no far end to taper to
    private static void CheckTapers(ModelExtrudeOptions options, double? amount)
    {
        Leans(options.Taper, "taper");
        if (options.SecondTaper is { } other)
            Leans(other, "second taper");
        if (amount is { } length && !double.IsFinite(length))
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"An extrusion's amount must be a finite number; it was {Formatting.Number(length)}.");
        // By 0 on its first side it is all on its second, if that has a length
        if (amount == 0 && !(options.SecondAmount > 0) && (options.Taper.Degrees != 0 || options.SecondTaper is { Degrees: not 0 }))
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, "An extrusion by 0 makes nothing: give an amount other than 0.");

        static void Leans(Angle taper, string what)
        {
            if (taper.Degrees != 0 && !(Math.Abs(taper.Degrees) < 90))
                throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"An extrusion's {what} must be between -90° and 90°; it was {Formatting.Number(taper.Degrees)}°.");
        }
    }

    private static Part ExtrudeShapes(IEnumerable<Shape> shapes, double? amount, Until? until, Shape? target, ModelExtrudeOptions? options,
                                      IEnumerable<IShape>? given = null) =>
        options?.Thin is not null ? ExtrudeCore([], amount, until, target, options, given, [.. shapes])
            : ExtrudeCore(FacesOf(shapes), amount, until, target, options ?? ModelExtrudeOptions.Default, given);

    // The faces given extruded, or with a thin wall asked for the walls along the profiles given
    private static Part ExtrudeCore(IReadOnlyList<Face> faces, double? amount, Until? until, Shape? target, ModelExtrudeOptions options,
                                    IEnumerable<IShape>? given = null, IReadOnlyList<Shape>? walled = null)
    {
        CheckSides(options, until is not null);
        using var log = HistoryLog.Open();
        // The object given, so what each sub-shape was derived from is known (decision 2759); all of it is the extrusion's
        if (given is not null)
            log.Bring(given);
        CheckTapers(options, amount);
        var made = InFrame.Run(ExtrudeNear, WarningLog.OpenIn, faces, walled, amount, until, target, options);
        // Kernel faces given carry no class: the extrusion is no surer than Unverified then
        if (made.Exact)
            Assured.Inputs(given);
        // A straight prism of a profile that is itself right by construction: each edge of its outline gives one flat or round wall,
        // square to the profile, so two walls meet only where their edges do, and the caps are the profile and its copy, an ordinary
        // height apart (kernel decision 88207)
        if (made.OnePrism && ShapeBuilders.OrdinarySizes(Math.Abs(amount!.Value)) && given?.Take(2).ToList() is [ModelShape profile]
            && GeneralChecks.ByConstruction(profile.AssuranceHeld) is { } plain)
            WarningLog.ByConstruction("it is a straight extrusion of a plain outline, which how it is built can't give the fault",
                                      Math.Min(plain.Least, Math.Abs(amount.Value)), Math.Max(plain.Most, Math.Abs(amount.Value)));
        // A flat face moved straight along a line that leaves its plane sweeps each point of space at most once, so two walls meet only where two edges of
        // the outline do, and a wall and an end only along an edge: the outline's own check, which was made, has said that its edges don't cross
        // (kernel decision 88207)
        else if (made.StraightPrisms)
            WarningLog.CannotCross($"it is a straight extrusion of {(faces.Count == 1 ? "a flat face, whose outline was" : "flat faces, whose outlines were")} checked, so its walls can't cross"
                                   + (faces.Count == 1 ? "" : "; its bodies weren't asked of each other"), Math.Abs(amount!.Value), Math.Abs(amount.Value));
        return (Part)made.Object();
    }

    [NearOrigin]
    private static Made ExtrudeNear(IReadOnlyList<Face> faces, IReadOnlyList<Shape>? walled, double? amount, Until? until, Shape? target, ModelExtrudeOptions options)
    {
        var (dir, both, taper, clean) = (options.Direction, options.BothDirections, options.Taper.Degrees, options.Clean);
        var (strayed, joined) = (0.0, false);
        if (walled is not null)
        {
            var walls = ThinWalls.Of(walled, options.Thin!, dir);
            (faces, strayed, joined) = (walls.Faces, walls.Deviation, walls.Joined);
        }
        // Only the direction is read, so a face's centre of mass isn't worked out
        var normals = new List<Direction3D>();
        foreach (var face in faces)
            // A non-planar face has no normal
            if (face.TryGetPlane(out _))
                normals.Add(FrameExtensions.NormalOf(face));

        if (dir is { } direction)
            // Override in the provided direction, whichever way it lies to the face (decision 3681: one along the face's X threw)
            normals = [.. faces.Select(_ => Frame3D.At(default, null, direction).ZDirection)];
        if (normals.Count != faces.Count)
            // The geometry decides it, so a refusal, and a result op's failure (decision 3374)
            throw Failures.Expected(ModelingDiagnostics.NotPlanar, "A direction is needed to extrude a non-planar face: give one in the options.",
                                    shapes: [.. faces.Where(f => !f.TryGetPlane(out _)).Select(f => (Shape)f)]);

        // The corners a taper rounds, the vertices named checked against the faces (decision 2923)
        var rounding = SolidExtensions.TaperRounding(options.TaperCorners, options.RoundedCorners.IsDefault ? [] : options.RoundedCorners, faces);
        var newSolids = new List<Shape>();
        // One face extruded both ways by an amount, untapered and cleaned, is one prism over twice the amount from the face
        // moved back by it, where build123d fuses two prisms and cleans (decision 3563): the same solid, its faces and edges
        // in another order. Only where the prism needs no clean (lines and circles along the normal, none in line with the
        // next): a profile the clean would merge (a circle in two arcs) came out of the fuse's clean less merged, so it, and
        // an unclean extrusion, are built as before, two prisms fused
        // The sides said one by one: two of their own, or from a start offset (decision 81203)
        bool sided = walled is not null || options.StartOffset != 0 || options.SecondAmount is not null || options.SecondTaper is not null;
        bool sidesPrism = sided && amount is not null && taper == 0 && (options.SecondTaper ?? options.Taper).Degrees == 0;
        bool onePrism = !sided && both && amount is not null && taper == 0 && faces.Count == 1 && clean
                        && TopoUtil.NothingToCleanAfterExtruding(faces[0], normals[0]);
        for (int i = 0; i < faces.Count; i++)
        {
            var (face, normal) = (faces[i], normals[i]);
            if (sided)
            {
                newSolids.AddRange(Sides(face, normal, i, amount, until, target, options, rounding, sidesPrism));
                continue;
            }
            if (onePrism)
            {
                var a = amount!.Value;
                newSolids.Add(Failures.Doing(() => "extrude", () =>
                {
                    var back = (Shape)face;
                    var start = back.Moved(Placement.Translation(normal * -a));
                    // The far cap and the moved profile's edges are new, as the fused halves' were: the profile, inside the
                    // solid, went (said as generated from it, not modified into it)
                    start = start.MadeBy(ModelHistory.FromRelocation(back, start).GeneratingInsteadOfModifying(ModelHistory.TrackedSubshapes([back])));
                    return (Solid)TopoUtil.Extrude(start, normal * (2 * a));
                }));
                continue;
            }
            foreach (var sign in both ? new[] { 1, -1 } : [1])
            {
                if (amount is { } a)
                {
                    newSolids.Add(taper == 0
                        ? Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(face, normal * a * sign))
                        : SolidExtensions.ExtrudeTaperOf(face, normal * a * sign, taper, options.MaxTaperDeviation, i, rounding,
                                                                         flipInner: !options.ReverseHoleTaper));
                }
                else
                {
                    if (target!.Value.IsEmpty)
                        throw new LayerArgumentException("The target to extrude up to is empty.", nameof(target));
                    var side = Failures.Doing(() => "extrude until", () => ExtrudeUntil.Of(face, target.Value, normal * sign, until!.Value, options.EndOffset, options.ExtendTarget));
                    newSolids.Add(both ? NamingEnds(side, face, _ => normal) : side);
                }
            }
        }

        // A prism of the faces along a line, untapered and not fused, is exact by representation: its walls the profile's curves
        // extruded, its caps the faces moved (decision 3430); a taper, an extrusion up to a shape and two halves fused state nothing
        bool twoWays = both || options.SecondAmount > 0;
        bool plain = faces.Count == 1 && walled is null && !sided && !both && dir is null && amount is not null && taper == 0
                     && (!clean || TopoUtil.NothingToCleanAfterExtruding(faces[0], normals[0]))
                     // A profile scaled since it was made is ordinary only if it is so still
                     && faces[0].Edges().All(e => ShapeBuilders.OrdinarySizes(e.Length));
        bool straight = walled is null && amount is { } far && taper == 0 && newSolids.Count == faces.Count
                        && faces.Zip(normals).All(f => IsCheckedFlat(f.First, f.Second, Math.Abs(far), Math.Abs(far) + Math.Abs(options.SecondAmount ?? far)));
        bool prisms = sided ? sidesPrism && (!twoWays || newSolids.Count == 1) : amount is not null && taper == 0 && (!both || onePrism);
        if (prisms)
        {
            if (joined)
                Assured.Boolean();
            if (strayed > 0)
                // A thin wall's side along a curve that is no line or arc is fitted, and measured on every span of its fit
                Assured.Figure(Figure.Measured(strayed, faces.SelectMany(f => f.Edges()).Max(e => Reach(e.PositionAt(0)) + e.Length)));
            else if (!joined)
                Assured.Exact(walled is null ? "an extrusion: exact by representation"
                                  : "a thin wall: lines and arcs moved across and extruded, exact by representation");
        }
        if (twoWays && newSolids.Count > 1)
        {
            // build123d fuses the last solid with all the others
            var last = newSolids[^1];
            newSolids = [FusedAfterSteps(last, newSolids.Take(newSolids.Count - 1), newSolids)];
        }
        straight &= prisms;
        int parts = straight && clean ? PartsOf(newSolids) : 0;
        if (clean)
        {
            // Plain prisms line up with their profiles, and one with nothing to merge needs no clean: its record is the prism's
            newSolids = [.. newSolids.Select((s, i) => prisms && TopoUtil.NothingToCleanAfterExtruding(faces[i], normals[i]) ? s
                                                      : until is null ? s.Clean() : ShapeBuilders.CleanKeepingValid(s))];
        }

        // A clean that merged nothing left the walls as they were made
        straight &= !clean || PartsOf(newSolids) == parts;

        // A taper's record is kept only where it names what became of every part of the profile: a step that rebuilds the
        // profile's edges without naming them (the loft a taper falls back on) would have them called new. Then Select.New
        // says it doesn't know, rather than give a wrong list. Who made what needs no record: all of it is the extrusion's
        var record = Recorded([.. faces], newSolids);
        ModelHistory? partial = null;
        if (walled is not null)
            // What of a wall came from which curve of the profile isn't recorded, so it isn't said
            record = null;
        if ((taper != 0 || options.SecondTaper is { Degrees: not 0 }) && record is not null && !record.KeepsAllOf(faces.Select(f => (Shape)f), TopoUtil.MakeCompound(newSolids), everyPiece: true))
            (record, partial) = (null, record);
        return new Made(newSolids, static s => new Part(new ShapeList<Shape>(s).Solids()), record, CreditRule.ConsumeAll, "Extrude")
        {
            Trust = TagTrust.Replaces, Partial = partial, Exact = prisms, OnePrism = plain, StraightPrisms = straight,
        };
    }

    // Whether a face is flat, bounded all round by its edges, its outline checked and right, and the direction leaves its plane by more than half a degree
    private static bool IsCheckedFlat(Face face, Vector3D along, double least, double most) =>
        face.GeometryKind == GeometryKind.Plane && ShapeBuilders.OrdinarySizes(least, most)
        && Math.Abs(new Vector3D(FrameExtensions.NormalOf(face)).Dot(along.Normalized())) >= 1e-2
        && TopoUtil.Explore(face, ShapeKind.Edge).All(static e => e.Orientation is Orientation.Forward or Orientation.Reversed && ((Edge)e).Tolerance <= 1e-5)
        && Kerf.Measurement.MeasureOperations.Bounds(face, optimal: false).TryGetValue(out var box) && !box.IsEmpty && ShapeBuilders.OrdinarySizes(box.Minimum.DistanceTo(box.Maximum))
        // The kernel's prism checks its profile too, and what a check has passed it needn't look at again
        && Kerf.Healing.HealingOperations.Validate((Shape)face).IsValid;

    private static int PartsOf(List<Shape> solids) => solids.Sum(static s => TopoUtil.Explore(s, ShapeKind.Face).Count + TopoUtil.Explore(s, ShapeKind.Edge).Count);

    // A point's largest coordinate, which the rounding of a distance measured there scales with
    private static double Reach(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));

    // The options that say an extrusion's sides, checked against each other
    private static void CheckSides(ModelExtrudeOptions options, bool until)
    {
        if (options.SecondAmount is not null && options.BothDirections)
            throw new LayerArgumentException("SecondAmount gives the second side its own length and BothDirections gives it the first's: give one of them.", nameof(options));
        if (options.SecondTaper is not null && options.SecondAmount is null && !options.BothDirections)
            throw new LayerArgumentException("SecondTaper was given for an extrusion with one side: give the second a length with SecondAmount, or extrude BothDirections.", nameof(options));
        if (options.EndOffset != 0 && !until)
            throw new LayerArgumentException("EndOffset is from the face an extrusion runs up to, and this one is by an amount: change the amount instead.", nameof(options));
        if (options.ExtendTarget && !until)
            throw new LayerArgumentException("ExtendTarget is for an extrusion up to a target, and this one is by an amount.", nameof(options));
        // A side that ends at a target has no length to taper by: it came out straight, without a word (decision 81214)
        if (until && options.Taper.Degrees != 0 && options.SecondAmount is null)
            throw new LayerArgumentException("An extrusion up to a target isn't tapered: leave Taper out, or extrude by an amount.", nameof(options));
        if (until && options.Taper.Degrees != 0)
            throw new LayerArgumentException("The side of an extrusion that ends at a target isn't tapered: leave Taper out, and give the side with a length SecondTaper.", nameof(options));
        if (until && options.SecondTaper is { Degrees: not 0 } && options.BothDirections)
            throw new LayerArgumentException("Both sides of the extrusion end at the target, and such a side isn't tapered: leave SecondTaper out.", nameof(options));
    }

    // One of two sides, ended by a target: its end faces, which the target gave it, as made from the profile, as those of a side by an amount are. With the profile gone
    // between the two sides, a tag on it is then on both ends (decision 87206)
    private static Shape NamingEnds(Shape side, Face profile, Func<Point3D, Vector3D> way)
    {
        if (side.History is not { } record)
            return side;
        var ends = side.Faces().Where(f => !Cells.Lies(f, profile) && !RunsAlong(f)).ToList();
        return side.MadeBy(record.AddingGenerated([.. ends.Select(f => ((Shape)profile, (Shape)f))]));

        bool RunsAlong(Face face) => new[] { 0.2, 0.5, 0.8 }.All(u => new[] { 0.2, 0.5, 0.8 }.All(v => way(face.PositionAt(u, v)) is var w
            && (w.Magnitude < 1e-9 || Math.Abs(face.NormalAt(u, v).Dot(w.Normalized())) < 1e-9)));
    }

    // One face's sides: each from the face moved by the start offset, the first up to its amount or its target, the second the other
    // way. Untapered sides by amounts are one prism, from the face moved back by the second's
    private static List<Shape> Sides(Face face, Direction3D normal, int index, double? amount, Until? until, Shape? target,
                                     ModelExtrudeOptions options, TaperOutline.Rounding? rounding, bool prism)
    {
        double first = amount is { } a ? Math.Abs(a) : 0;
        double second = options.BothDirections ? first : options.SecondAmount ?? 0;
        // The first side's way along the normal
        double way = amount is < 0 || until is Until.Previous or Until.First ? -1 : 1;
        Face Start(Vector3D by)
        {
            if (by.Magnitude == 0)
                return face;
            var given = (Shape)face;
            var start = given.Moved(Placement.Translation(by));
            // As a symmetric extrusion's: the profile isn't in the solid, so what is made at the start is generated from it
            return (Face)start.MadeBy(ModelHistory.FromRelocation(given, start).GeneratingInsteadOfModifying(ModelHistory.TrackedSubshapes([given])));
        }
        if (prism)
            return [Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(Start(normal * (options.StartOffset - way * second)),
                                                                                  normal * (way * (first + second))))];
        var offset = normal * options.StartOffset;
        var from = Start(offset);
        var corners = rounding is null ? null : new TaperOutline.Rounding([.. rounding.At.Select(p => p + offset)]);
        Solid By(double along, double length, double degrees) => degrees == 0
            ? Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(from, normal * (along * length)))
            : SolidExtensions.ExtrudeTaperOf(from, normal * (along * length), degrees, options.MaxTaperDeviation, index, corners, flipInner: !options.ReverseHoleTaper);
        Shape UpTo(Vector3D along, Until to)
        {
            if (target!.Value.IsEmpty)
                throw new LayerArgumentException("The target to extrude up to is empty.", nameof(target));
            var side = Failures.Doing(() => "extrude until", () => ExtrudeUntil.Of(from, target.Value, along, to, options.EndOffset, options.ExtendTarget));
            return second > 0 || options.BothDirections ? NamingEnds(side, from, _ => along) : side;
        }
        var sides = new List<Shape>();
        if (until is { } stop)
        {
            sides.Add(UpTo(normal, stop));
            if (options.BothDirections)
                sides.Add(UpTo(-normal, stop));
        }
        else if (first > 0 || second == 0)
            sides.Add(By(way, first, options.Taper.Degrees));
        if (second > 0)
            sides.Add(By(-way, second, (options.SecondTaper ?? options.Taper).Degrees));
        return sides;
    }

    // ---- project_workplane ----

    /// <summary>
    /// A workplane, for a sketch or line, with a known origin and X direction: <paramref name="distance"/> from
    /// <paramref name="origin"/> along <paramref name="projectionDirection"/>, normal to it, its origin and X direction being the
    /// projections of <paramref name="origin"/> and <paramref name="xDirection"/> onto it.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="xDirection"/> is perpendicular to <paramref name="projectionDirection"/>.</exception>
    public static Frame3D ProjectWorkplane(Point3D origin, Vector3D xDirection, Vector3D projectionDirection, double distance)
    {
        // Phase 5: in builder mode this is only valid in a BuildPart
        var x = xDirection.Normalized();
        var projection = projectionDirection.Normalized();

        // Create a preliminary workplane without x direction set
        var workplaneOrigin = origin + projection * distance;
        var workplane = Frame3D.At(workplaneOrigin, zDirection: projection);

        // Project a point off the origin to find the projected x direction
        var screen = ShapeBuilders.RectangleFace(1e9, 1e9, workplane);
        var xDirPointAxis = Axis3D.Through(origin + x, projection);
        var found = screen.FindIntersectionPoints(xDirPointAxis);
        if (found.Count == 0)
            throw new LayerArgumentException("The X direction is perpendicular to the projection direction.");

        // Set the workplane's x direction
        return workplane.WithXDirection(found[0].Point - workplaneOrigin);
    }

    /// <inheritdoc cref="ProjectWorkplane(Point3D, Vector3D, Vector3D, double)"/>
    public static Frame3D ProjectWorkplane(Vertex origin, Vertex xDirection, Vector3D projectionDirection, double distance) =>
        ProjectWorkplane(origin.Point, xDirection.Point.ToVector(), projectionDirection, distance);

    // ---- revolve ----

    // A face revolved into a solid, on a copy of the profile as build123d revolves (BRepPrimAPI_MakeRevol with copy), made
    // from it (before D3, the public Solid.Revolve, which only Revolve used)
    private static Solid RevolvedSolid(Face section, Angle angle, Axis3D axis) =>
        Failures.Doing(() => "revolve", () =>
        {
            var revolved = Reasons.Said(ModelingDiagnostics.ConstructionFailed, () => Failures.Get(section.Revolve(axis, angle, copyProfile: true), () => "revolve"),
                                        () => Reasons.CrossesAxis(section, axis));
            return ((Solid)revolved.Shape).MadeFrom(revolved.History, [section]);
        });

    /// <summary>
    /// The faces of the profiles revolved through <paramref name="angle"/> about <paramref name="axis"/>. The axis is
    /// usually in the plane of the profile, but needn't be. Past a full turn by no more than rounding is a full turn.
    /// </summary>
    /// <param name="profiles">Faces, or shapes whose faces are revolved.</param>
    /// <param name="axis">The axis to revolve about.</param>
    /// <param name="angle">The angle to revolve through, at most a full turn either way; null for a full turn, 360° (2π radians).</param>
    /// <param name="options">The second side and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentException">No profiles are given, or <paramref name="angle"/> is 0 or more than a full turn, by itself or with its second side.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when the profiles have no faces but aren't all
    /// empty (a sketch of points, a curve), carrying what they have.
    /// </returns>
    public static Result<Part> Revolve<T>(IEnumerable<T> profiles, Axis3D axis, Angle? angle = null, ModelRevolveOptions? options = null) where T : struct, IShape =>
        Failures.Try(() => RevolveOrThrow(Shapes(profiles), axis, angle ?? Angle.FromDegrees(360.0), options ?? ModelRevolveOptions.Default));

    internal static Part RevolveOrThrow(IEnumerable<Shape> profiles, Axis3D axis, Angle angle, ModelRevolveOptions options, IEnumerable<IShape>? given = null)
    {
        // A revolution of the profiles is exact by representation: surfaces of revolution of their curves (decision 3430)
        Assured.Exact("a revolution: exact by representation");
        // Kernel profiles given carry no class: the revolution is no surer than Unverified then
        Assured.Inputs(given);
        using var log = HistoryLog.Open();
        if (given is not null)
            log.Bring(given);
        // Phase 5: in builder mode the profiles default to the pending faces, and the result is combined with mode
        var profileList = profiles?.ToList() ?? [];

        // None, or past a full turn, is refused (decision 87601): whole turns were taken off, and 361° made a sliver of 1°
        var swept = SweptAngle.Degrees(angle, nameof(angle), "A revolution");
        // Two sides are one revolution through them both, from the profile turned back by the second (decision 81205)
        if (options.SecondAngle is not null && options.BothDirections)
            throw new LayerArgumentException("SecondAngle gives the second side its own angle and BothDirections gives it the first's: give one of them.", nameof(options));
        double sign = Math.Sign(swept), second = options.BothDirections ? Math.Abs(swept) : options.SecondAngle?.Degrees ?? 0;
        if (second > 0)
        {
            var total = Math.Abs(swept) + second;
            if (total > 360 * (1 + Checks.Hair))
                throw new LayerArgumentException($"The two sides turn {Formatting.Number(Math.Abs(swept))} and {Formatting.Number(second)} degrees, more than a full turn together: they would overlap.", nameof(options));
            swept = sign * (total > 360 * (1 - 1e-12) ? 360 : total);
        }

        if (profileList.Count == 0)
            throw new LayerArgumentException("No profiles provided");
        var profileFaces = new ShapeList<Shape>(profileList).Faces();
        // Profiles that are something but have no faces (points, a curve) would revolve to nothing
        if (profileFaces.Count == 0 && profileList.Any(p => !p.IsEmpty))
            throw Failures.NoFaces("revolve", profileList);

        return (Part)InFrame.Run(RevolveNear, WarningLog.OpenIn, (IReadOnlyList<Face>)[.. profileFaces], axis, swept, -sign * second, options).Object();
    }

    [NearOrigin]
    private static Made RevolveNear(IReadOnlyList<Face> profileFaces, Axis3D axis, double swept, double back, ModelRevolveOptions options)
    {
        var newSolids = profileFaces.Select(p => (Shape)RevolvedSolid(TurnedBack(p, axis, back), Angle.FromDegrees(swept), axis)).ToList();
        if (options.Clean)
            newSolids = [.. newSolids.Select(s => s.Clean())];

        // Of two sides the profile is inside: its tag goes to both ends, as an extrusion's both ways does (decision 77001)
        return new Made(newSolids, static s => new Part(s), Recorded([.. profileFaces], newSolids), CreditRule.ConsumeAll, "Revolve")
        {
            Trust = back != 0 ? TagTrust.Replaces : TagTrust.Sure,
        };
    }

    // A profile turned about the axis, for a revolution to start from; what is made there is generated from the profile, which is inside
    // the solid, as an extrusion both ways' is
    private static Face TurnedBack(Face face, Axis3D axis, double degrees)
    {
        if (degrees == 0)
            return face;
        var given = (Shape)face;
        var start = given.Moved(Placement.Rotation(axis, Angle.FromDegrees(degrees)));
        return (Face)start.MadeBy(ModelHistory.FromRelocation(given, start).GeneratingInsteadOfModifying(ModelHistory.TrackedSubshapes([given])));
    }

    /// <summary>
    /// The faces of the profile revolved about <paramref name="axis"/> up to <paramref name="target"/>: with <see cref="Until.Next"/> to the
    /// first of its faces each part of the profile meets, turning as a positive angle does; with <see cref="Until.Last"/> to the last; and
    /// with <see cref="Until.Previous"/> and <see cref="Until.First"/> the same, turning the other way.
    /// </summary>
    /// <param name="profile">A face or sketch, or a shape whose faces are revolved.</param>
    /// <param name="axis">The axis to revolve about.</param>
    /// <param name="until">Which face of the target to stop at.</param>
    /// <param name="target">What to revolve up to: a part, or a face.</param>
    /// <param name="options">The second side and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> is null.</exception>
    /// <exception cref="ArgumentException">The target is empty, or the options contradict each other.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.ExtentNotReached"/> when the target doesn't stop the whole profile within a
    /// turn (it is beside the revolution, or covers part of it), <see cref="ModelingDiagnostics.NotPlanar"/> when a face isn't planar, and
    /// <see cref="ModelingDiagnostics.NoFaces"/> as for a revolution by an angle.
    /// </returns>
    public static Result<Part> Revolve(IShape profile, Axis3D axis, Until until, Shape target, ModelRevolveOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => RevolveUntil(profile, axis, until, target, options ?? ModelRevolveOptions.Default));
    }

    private static Part RevolveUntil(IShape profile, Axis3D axis, Until until, Shape target, ModelRevolveOptions options)
    {
        if (target.IsEmpty)
            throw new LayerArgumentException("The target to revolve up to is empty.", nameof(target));
        if (options.SecondAngle is not null && options.BothDirections)
            throw new LayerArgumentException("SecondAngle gives the second side its own angle and BothDirections takes it up to the target: give one of them.", nameof(options));
        using var log = HistoryLog.Open();
        log.Bring([profile]);
        var shape = profile.AsShape();
        var faces = shape.Faces();
        if (faces.Count == 0 && !shape.IsEmpty)
            throw Failures.NoFaces("revolve", [shape]);
        if (faces.Where(f => !f.TryGetPlane(out _)).Select(f => (Shape)f).ToList() is { Count: > 0 } bent)
            throw Failures.Expected(ModelingDiagnostics.NotPlanar, "A revolution up to a target needs a planar profile.", shapes: [.. bent]);
        var made = InFrame.Run(RevolveUntilNear, WarningLog.OpenIn, (IReadOnlyList<Face>)faces, axis, until, target, options);
        Assured.Boolean();
        Assured.Inputs([profile]);
        // The target is a kernel shape, which carries no class
        Assured.Unclassed();
        return (Part)made.Object();
    }

    [NearOrigin]
    private static Made RevolveUntilNear(IReadOnlyList<Face> faces, Axis3D axis, Until until, Shape target, ModelRevolveOptions options)
    {
        var way = until is Until.Previous or Until.First ? -1 : 1;
        var last = until is Until.Last or Until.First;
        var solids = new List<Shape>();
        foreach (var face in faces)
        {
            List<Shape> sides = [Stopped(face, axis, way, last, target)];
            if (options.BothDirections)
                sides.Add(Stopped(face, axis, -way, last, target));
            else if (options.SecondAngle is { Degrees: > 0 } second)
                sides.Add(RevolvedSolid(face, Angle.FromDegrees(-way * second.Degrees), axis));
            if (sides.Count == 2)
                sides = [.. sides.Select((s, i) => i == 0 || options.BothDirections ? NamingEnds(s, face, p => axis.Direction.ToVector().Cross(p - axis.Origin)) : s)];
            // Past where the first side stopped the two would overlap, which a fuse hides
            if (sides.Count == 2 && TopoUtil.BoolOp([sides[0]], [sides[1]], BooleanKind.Common).Solids().Sum(s => s.Volume) > 1e-9 * sides[1].Solids().Sum(s => s.Volume))
                throw Failures.Expected(ModelingDiagnostics.RevolveFailed,
                    "The second side runs on past where the first stops at the target: together they are more than a full turn.", shapes: target);
            solids.Add(sides.Count == 1 ? sides[0] : sides[0].Fuse(sides.Skip(1)).AfterSteps(sides));
        }
        if (options.Clean)
            solids = [.. solids.Select(ShapeBuilders.CleanKeepingValid)];
        return new Made(solids, static s => new Part(new ShapeList<Shape>(s).Solids()), Recorded([.. faces], solids), CreditRule.ConsumeAll, "Revolve")
        {
            Trust = options.BothDirections || options.SecondAngle is { Degrees: > 0 } ? TagTrust.Replaces : TagTrust.Sure,
        };
    }

    // The most a revolution turns looking for its target: short of the full turn, so that its two ends are apart
    private const double NearlyATurn = 359.75;

    // A face revolved until the target stops it: the piece holding the profile, of those the target's faces cut a nearly full turn into;
    // up to the last face, every piece but those the target never stops
    private static Shape Stopped(Face face, Axis3D axis, int way, bool last, Shape target)
    {
        var turn = Angle.FromDegrees(way * NearlyATurn);
        var body = RevolvedSolid(face, turn, axis);
        var end = (Face)((Shape)face).Moved(Placement.Rotation(axis, turn));
        ModelingException Unreached(string why) => Failures.Expected(ModelingDiagnostics.ExtentNotReached, $"The revolution isn't stopped by the target: {why}", shapes: target);
        // Any point of the profile off the axis tells how far round another is
        var from = face.Edges().SelectMany(e => new[] { e.PositionAt(0), e.PositionAt(0.5) }).MaxBy(p => (p - axis.Origin).Cross(axis.Direction.ToVector()).Magnitude);
        var to = ((Shape)Kerf.Construction.ShapeFactory.VertexAt(from)).Moved(Placement.Rotation(axis, turn)).Vertices()[0].Point;
        Cells.Stop? stop;
        try
        {
            stop = Cells.UpTo(body, target, face, end, new Flow.About(axis, way, from), new Flow.About(axis, -way, to), last);
        }
        catch (Flow.Untold e)
        {
            throw Failures.Expected(ModelingDiagnostics.RevolveFailed, $"Where the revolution stops at the target can't be told: {e.Message}. Revolve up to one of its faces, or by an angle.", shapes: target);
        }
        if (stop is null)
            throw Unreached("the profile lies partly inside it, so where it starts from isn't told. Give a profile wholly inside or outside.");
        if (!stop.Whole)
            throw Unreached(string.Create(CultureInfo.InvariantCulture, $"some or all of the profile passes beside it, or through a hole in it, all the way round. (Its faces are looked for up to {NearlyATurn}° round: one further on, just behind the profile, isn't seen.)"));
        var kept = stop.Kept;
        if (!(Math.Abs(kept.Sum(p => Cells.On(p, face)) - face.Area) <= 1e-6 * face.Area))
            throw Unreached("the profile lies in one of its faces, or partly inside it, so where it starts from isn't told.");
        try
        {
            return Cells.Joined(kept);
        }
        catch (Flow.Untold e)
        {
            throw Failures.Expected(ModelingDiagnostics.RevolveFailed, $"The revolution up to the target came out wrong: {e.Message}. Revolve up to one of its faces, or by an angle.", shapes: target);
        }
    }

    /// <summary>
    /// The faces of the profile revolved through <paramref name="angle"/> about <paramref name="axis"/>. The axis is usually
    /// in the plane of the profile, but needn't be. Past a full turn by no more than rounding is a full turn.
    /// </summary>
    /// <param name="profile">A face or sketch, or a shape whose faces are revolved.</param>
    /// <param name="axis">The axis to revolve about.</param>
    /// <param name="angle">The angle to revolve through, at most a full turn either way; null for a full turn, 360° (2π radians).</param>
    /// <param name="options">The second side and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="angle"/> is 0, or more than a full turn.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when the profile has no faces but isn't empty (a
    /// sketch of points, a curve), carrying what it has.
    /// </returns>
    public static Result<Part> Revolve(IShape profile, Axis3D axis, Angle? angle = null, ModelRevolveOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => RevolveOrThrow([profile.AsShape()], axis, angle ?? Angle.FromDegrees(360.0), options ?? ModelRevolveOptions.Default, [profile]));
    }

    // ---- section ----

    /// <summary>
    /// The cross sections of an object by planes (by default Frame3D.XZ), each moved <paramref name="height"/> along its
    /// normal.
    /// </summary>
    /// <returns>The sections, in a sketch (an empty object gives an empty one), or a failure where the kernel can't
    /// intersect the object with a plane, with its code.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="planes"/> is null.</exception>
    public static Result<Sketch> Section(Shape shape, IEnumerable<Frame3D> planes, double height = 0.0, bool clean = true)
    {
        LayerArgumentNullException.ThrowIfNull(planes);
        return Failures.Try(() => SectionOrThrow(shape, planes, height, clean));
    }

    private static Sketch SectionOrThrow(Shape obj, IEnumerable<Frame3D> sectionBy, double height, bool clean)
    {
        // Phase 5: in builder mode the object defaults to the builder's part and the planes to its workplanes

        var bbox = obj.BoxWithWarnings(optimal: false);
        // Nothing has no section: the planes would be faces of no size, which aren't valid (decision 2029)
        if (bbox.IsEmpty)
            return new Sketch();
        // Each plane's square lies about the object, not about the plane's origin (decision 3651). A point would make planes
        // of no size too
        var reach = Math.Max(bbox.Diagonal, 1.0);

        var planes = sectionBy.Select(plane =>
            ShapeBuilders.PlaneFaceAbout(Frame3D.At(plane.Origin + plane.ZDirection * height, zDirection: plane.ZDirection), bbox.Center, reach));

        var newObjects = new List<Shape>();
        foreach (var plane in planes)
            newObjects.AddRange(obj.Intersect(plane));
        if (clean)
            newObjects = [.. newObjects.Select(r => r.Clean())];

        return new Sketch(newObjects);
    }

    /// <inheritdoc cref="Section(Shape, IEnumerable{Frame3D}, double, bool)"/>
    public static Result<Sketch> Section(Shape shape, Frame3D? plane = null, double height = 0.0, bool clean = true) =>
        Section(shape, [plane ?? Frame3D.XZ], height, clean);

    // ---- thicken ----

    /// <summary>
    /// Solids made from the faces of a face, sketch or shell, which may be non-planar, by thickening them along their
    /// normals by <paramref name="amount"/> (its sign giving the direction). <see cref="ModelThickenOptions.NormalOverride"/>
    /// says which way is up. Faces that meet at bends are thickened as one sheet, mitred there (decision 88801); where one can't
    /// be, a warning says so (<see cref="ModelingDiagnostics.ThickenCornerNotJoined"/>,
    /// <see cref="ModelingDiagnostics.ThickenCornerRounded"/>).
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="sheet"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="amount"/> is zero or not a number.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when <paramref name="sheet"/> has no faces but
    /// isn't empty, carrying what it has.
    /// </returns>
    public static Result<Part> Thicken(IShape sheet, double amount, ModelThickenOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(sheet);
        // A thickness of nothing, or not a number, is misuse, checked first as Hollow checks it
        if (!double.IsFinite(amount) || amount == 0)
            throw new LayerArgumentOutOfRangeException(nameof(amount), amount, "A thickness must be a non-zero number.");
        return Failures.Try(() => ThickenOrThrow(sheet.AsShape(), amount, options, [sheet]));
    }

    internal static Part ThickenOrThrow(Shape toThicken, double amount, ModelThickenOptions? options, IEnumerable<IShape>? given = null)
    {
        // Phase 5: in builder mode the faces default to the pending faces, and the result is combined with mode.
        // Phase 7: a sheet Shell with SheetMetalParameters (and BuildSheet's pending sheets) is thickened as sheet material
        var faces = toThicken.Faces();
        if (faces.Count == 0 && !toThicken.IsEmpty)
            throw Failures.NoFaces("thicken", [toThicken]);
        return ThickenCore(faces, amount, options ?? ModelThickenOptions.Default, given);
    }

    /// <summary>The faces of the shapes thickened by <paramref name="amount"/>, as one part.</summary>
    /// <param name="faces">Faces, or shapes whose faces are thickened.</param>
    /// <param name="amount">The thickness: its sign gives the direction, along the faces' normals or against them.</param>
    /// <param name="options">Which way is up, both ways and the clean; null for the defaults.</param>
    /// <inheritdoc cref="Thicken(IShape, double, ModelThickenOptions?)"/>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
    public static Result<Part> Thicken<T>(IEnumerable<T> faces, double amount, ModelThickenOptions? options = null) where T : struct, IShape
    {
        LayerArgumentNullException.ThrowIfNull(faces);
        CheckThickness(amount);
        return Failures.Try(() => ThickenCore(ThickenFacesOf(Shapes(faces)), amount, options ?? ModelThickenOptions.Default));
    }

    /// <inheritdoc cref="Thicken{T}(IEnumerable{T}, double, ModelThickenOptions?)"/>
    public static Result<Part> Thicken(IEnumerable<IShape> faces, double amount, ModelThickenOptions? options = null)
    {
        var given = Listed(faces);
        CheckThickness(amount);
        return Failures.Try(() => ThickenCore(ThickenFacesOf(Shapes(given)), amount, options ?? ModelThickenOptions.Default, given));
    }

    private static void CheckThickness(double amount)
    {
        if (!double.IsFinite(amount) || amount == 0)
            throw new LayerArgumentOutOfRangeException(nameof(amount), amount, "A thickness must be a non-zero number.");
    }

    // As for one shape: a face as given, another shape's faces, which it must have unless it's empty
    private static List<Face> ThickenFacesOf(IEnumerable<Shape> shapes) =>
        [.. shapes.SelectMany(s =>
        {
            if (s.TryAs<Face>(out var face))
                return [face];
            var faces = s.Faces();
            if (faces.Count == 0 && !s.IsEmpty)
                throw Failures.NoFaces("thicken", [s]);
            return (IEnumerable<Face>)faces;
        })];

    internal static Part ThickenOrThrow(IEnumerable<Face> toThicken, double amount, ModelThickenOptions? options)
    {
        LayerArgumentNullException.ThrowIfNull(toThicken);
        return ThickenCore([.. toThicken], amount, options ?? ModelThickenOptions.Default);
    }

    // The pieces of an operation fused, with their records and the fuse's. Theirs are read first: pieces that don't meet are
    // the same solids in the result, which the fuse's record is then noted of (decision 77010)
    internal static Shape FusedAfterSteps(Shape first, IEnumerable<Shape> rest, IReadOnlyList<Shape> pieces)
    {
        List<(Shape, ModelHistory?)> records = [.. pieces.Select(p => (p, p.History))];
        var fused = first.Fuse(rest);
        return fused.History is { } step ? fused.MadeBy(ModelHistory.AfterSteps(records, step)) : fused;
    }

    private static Part ThickenCore(IReadOnlyList<Face> faces, double amount, ModelThickenOptions options, IEnumerable<IShape>? given = null)
    {
        using var log = HistoryLog.Open();
        if (given is not null)
            log.Bring(given);
        var (normalOverride, both, clean) = (options.NormalOverride, options.BothDirections, options.Clean);
        // The coincidence tolerance (decision 3704): the one given, or the offset rule's for this thickness on these faces
        double tolerance = ToleranceSizes.OffsetTolerance(options.Tolerance, [.. faces], amount, "thickening");
        // The way Solid.ThickenCore turns the thickness, by the normal at the face's middle
        double[] way = faces.Count < 2 ? [] : [.. faces.Select(f => f.NormalAt(f.Center()).Dot(normalOverride ?? f.NormalAt()) < 0 ? -amount : amount)];
        double[][] ways = [.. way.Select(w => both ? new[] { w, -w } : [w])];
        // Faces that lie edge to edge at a corner without sharing the edge are sewn, to be one sheet
        double reach = faces.Count < 2 ? tolerance : Math.Min(tolerance, Sewing.Tolerance(null, [.. faces], state: false));
        // Where it isn't said to which side each goes, faces beside each other whose normals disagree are told of (decision 88808)
        List<(int First, int Second, Edge Edge)>? disagree = both || normalOverride is not null ? null : [];
        var touching = ThickenCorners.Touching(faces, ways, tolerance, reach, disagree);
        var sewn = ThickenSheets.Sewn(faces, touching, reach);
        var joinable = sewn?.Faces ?? faces;
        var corners = ThickenCorners.Of(joinable, ways, tolerance);
        var sheets = faces.Count < 2 ? [] : ThickenSheets.Of(joinable, way, corners, both);
        corners.AddRange(touching.Where(t => !corners.Exists(c => (c.First, c.Second) == (t.First, t.Second) || (c.Second, c.First) == (t.First, t.Second))));
        var opposed = faces.Count < 2 || disagree is null ? [] : ThickenSheets.Opposed(joinable, way, tolerance);
        // Those that only touch, unless they were sewn with others
        List<Edge> against = [.. opposed.Select(c => c.Edge),
                              .. (disagree ?? []).Where(d => !opposed.Exists(c => (c.First, c.Second) == (d.First, d.Second) || (c.Second, c.First) == (d.First, d.Second))).Select(d => d.Edge)];
        // Each face's own slab, or one each way
        var slabs = new List<Shape>?[faces.Count];
        List<Shape> SlabsOf(int i) => slabs[i] ??= Slabs(faces[i]);
        // What each face is thickened to: its slabs; or, at a sheet's first face, the whole sheet, and nothing at its others
        // (decision 88801)
        var whole = new List<Shape>?[faces.Count];
        void Put(ThickenSheets.Sheet sheet, Shape joined)
        {
            foreach (var i in sheet.Faces)
                whole[i] = i == sheet.Faces[0] ? [joined] : [];
            if (sheet.Uncrossed is var (solid, passed))
                WarningLog.AskedCrossing(solid, passed);
        }
        // The volume of a face's slab, to the side the sheet's shell is thickened to, or its other
        double SlabVolume(ThickenSheets.Sheet sheet, int i, bool other) =>
            faces[i].GeometryKind == GeometryKind.Plane ? Math.Abs(amount) * faces[i].Area
            : !both ? SlabsOf(i)[0].Volume
            : SlabsOf(i)[sheet.Turned[i] == way[i] < 0 == other ? 1 : 0].Volume;
        Shape? JoinedOf(ThickenSheets.Sheet sheet, Func<Shape, bool>? slabsHold = null) =>
            Failures.Doing(() => "thicken", () => ThickenSheets.Joined(sheet, joinable, amount, both, tolerance, faces, sewn?.Record,
                                                                       (i, other) => SlabVolume(sheet, i, other), clean, slabsHold));
        if (normalOverride is { } up)
            foreach (var face in faces)
                QuietChecks.ThickenSide(face, up);
        // Slabs leave a wedge out outside a corner: the sheet is thickened as one
        foreach (var sheet in sheets.Where(s => s.SlabsWrong))
            if (JoinedOf(sheet) is { } joined)
                Put(sheet, joined);
        // Inside its corners slabs lap, and are the sheet where the faces' other edges are square to the bend; elsewhere their
        // ends stick out past it, which its volume as one tells
        List<Shape>? newSolids = null;
        foreach (var sheet in sheets.Where(s => !s.SlabsWrong && s.Corners.Count > 0))
        {
            if (sheet.Corners.TrueForAll(c => ThickenCorners.Square(c, joinable, amount)))
            {
                sheet.SlabsHold = true;
                continue;
            }
            // A trial, so that a fuse not kept warns of nothing, and one kept isn't made twice
            List<Shape>? fused = null;
            IReadOnlyList<Diagnostic> said = [];
            var joined = JoinedOf(sheet, made =>
            {
                using var trial = WarningLog.Trying();
                fused = FusedOf([.. sheet.Faces.SelectMany(SlabsOf)]);
                said = trial.Raised;
                var agree = ThickenSheets.Agree(sheet, fused[0], made, amount, tolerance);
                if (agree is null)
                    sheet.Why = "its edges came out too open to compare";
                return agree != false;
            });
            if (joined is { } better)
                Put(sheet, better);
            else if (fused is not null && sheet.Faces.Count == faces.Count)
            {
                foreach (var warning in said)
                    WarningLog.Raise(warning);
                newSolids = fused;
            }
        }
        try
        {
            newSolids ??= Fused();
            // A bend too slight to be a corner, under the tolerance, may leave slabs apart that the sheet as one doesn't
            if (sheets.Exists(s => s.Corners.Count == 0) && newSolids.Sum(s => s.Solids().Count) > faces.Count - sheets.Sum(s => s.Faces.Count - 1))
            {
                foreach (var sheet in sheets.Where(s => s.Corners.Count == 0))
                    if (JoinedOf(sheet) is { } joined)
                        Put(sheet, joined);
                newSolids = Fused();
            }
        }
        finally
        {
            // Said of a refusal too, as what is wrong with the slabs may be why
            var unjoined = sheets.Where(s => s.Why is not null).SelectMany(s => s.Corners).ToHashSet();
            ThickenCorners.Warn([.. corners.Where(c => unjoined.Contains(c) || !sheets.Exists(s => s.Corners.Contains(c)))],
                                (sheets.Find(s => s.Why is not null && s.SlabsWrong) ?? sheets.Find(s => s.Why is not null))?.Why
                                ?? (touching.Exists(corners.Contains) ? "they lie edge to edge there but share no edge" : "more than two of them share an edge"));
            ThickenCorners.WarnOpposed(against);
        }
        if (clean)
            newSolids = [.. newSolids.Select(s => sheets.Exists(t => t.Cleaned is { } c && c.IsSame(s)) ? s : s.Clean())];
        // Each face is kept as one side of its solid, the far side generated from it and the walls from its edges: a record
        // that doesn't say where a face, edge or vertex went would call its kept self new, so it is dropped and Select.New
        // says it doesn't know (decision 2763). Thickened both ways, the face is inside and goes, so that is unknown too
        var record = Recorded([.. faces], newSolids);
        ModelHistory? partial = null;
        if (record is not null && !record.KeepsAllOf(faces.Select(f => (Shape)f), TopoUtil.MakeCompound(newSolids), everyPiece: true))
            (record, partial) = (null, record);
        // Everything thickened is the thickening's own, whatever its record says: the faces are consumed
        return (Part)new Part(newSolids).MadeBy(record, CreditRule.ConsumeAll, "Thicken", trust: TagTrust.Replaces, partial: partial);

        static List<Shape> FusedOf(List<Shape> all) => all.Count > 1 ? [FusedAfterSteps(all[0], all.Skip(1), all)] : all;

        List<Shape> Fused() => FusedOf([.. Enumerable.Range(0, faces.Count).SelectMany(i => whole[i] ?? SlabsOf(i))]);

        // A face thickened by itself: its slab, or one each way
        List<Shape> Slabs(Face face)
        {
            var faceNormal = normalOverride ?? face.NormalAt();
            var made = new List<Shape>();
            foreach (var sign in both ? new[] { 1, -1 } : [1])
            {
                var slab = Failures.Doing(() => "thicken", () => SolidExtensions.ThickenCore(face, amount, faceNormal * sign, tolerance));
                // The walls, which the kernel's record says nothing of, told from what it does say (decision 2759), before a fuse
                // or a clean-up takes away the edges they are told by (decision 77008)
                made.Add(slab.History is { } kernels ? slab.MadeBy(kernels.NamingWalls([face], slab)) : slab);
            }
            return made;
        }
    }
}
