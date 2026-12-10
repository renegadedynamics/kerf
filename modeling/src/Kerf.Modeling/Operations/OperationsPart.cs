using Kerf.Construction;
using Kerf.Healing;
using Kerf.Modeling;

namespace Kerf.Modeling;

public static partial class Operations
{
    // ---- draft ----

    /// <summary>
    /// <paramref name="target"/>, a solid, with a draft of <paramref name="angle"/> applied to the faces about
    /// <paramref name="neutralPlane"/>.
    /// </summary>
    /// <exception cref="ArgumentException">The target isn't a single solid.</exception>
    /// <returns>
    /// The drafted part, or the failure (<see cref="ModelingDiagnostics.DraftFailed"/>) if the draft can't be made, a face
    /// isn't a plane, cylinder or cone (those faces are its shapes), or <see cref="ModelingDiagnostics.ForeignSelection"/> if a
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
        // A face of another kind is the selection's failure, as one the kernel can't draft is, naming the faces (Swarf's request 14)
        if (unsupported.Count > 0)
        {
            var kinds = string.Join(", ", unsupported.Select(f => f.GeometryKind.ToString()).Distinct());
            throw Failures.Expected(ModelingDiagnostics.DraftFailed,
                                    faceList.Count == 1 ? $"The face to draft is a {kinds}: a draft takes planes, cylinders and cones only."
                                    : $"{unsupported.Count} of the {faceList.Count} faces to draft {(unsupported.Count == 1 ? "is" : "are")} of a kind a draft doesn't take ({kinds}): it takes planes, cylinders and cones only.",
                                    shapes: [.. unsupported.Select(f => (Shape)f)]);
        }

        // Check that the faces are of the one Solid
        var parentSolids = target.Solids();
        if (parentSolids.Count != 1)
            throw new ArgumentException("Topological parent must be a single Solid");

        // Create the drafted solid
        // A face that can't be drafted is a failure whose first error holds the face
        var newSolid = parentSolids[0].Draft(faceList, neutralPlane, Angle.FromDegrees(angle));

        // Phase 5: in builder mode the drafted solid replaces the builder's part
        return (Part)new Part([newSolid]).MadeBy(ModelHistory.Of([newSolid]), CreditRule.Carry, "Draft");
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
    /// <param name="options">The direction, both ways, a taper and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> is null.</exception>
    /// <exception cref="ArgumentException">A face is non-planar and no direction is given.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when <paramref name="profile"/> has no faces but
    /// isn't empty (a sketch of points, a curve), carrying what it has. An empty one gives an empty part. A taper fails
    /// rather than be wrong: <see cref="ModelingDiagnostics.TaperChangesShape"/> past the length at which a face's outline,
    /// moved by the taper, changes shape (that length its <see cref="DiagnosticValue.Bound"/>);
    /// <see cref="ModelingDiagnostics.TaperNotOffset"/> where the kernel can't offset the outline;
    /// <see cref="ModelingDiagnostics.TaperInexact"/> where the solid built can't be confirmed as the taper, carrying it. A
    /// taper built whose sides stray from the taper's beyond the tolerance carries the warning
    /// <see cref="ModelingDiagnostics.TaperApproximate"/>, saying how far; so do the warnings of the steps it took.
    /// </returns>
    public static Result<Part> Extrude(IShape profile, double amount, ModelExtrudeOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => ExtrudeOrThrow(profile.AsShape(), amount, options, [profile]));
    }

    internal static Part ExtrudeOrThrow(Shape toExtrude, double amount, ModelExtrudeOptions? options, IEnumerable<IShape>? given = null)
    {
        // Phase 5: in builder mode the faces default to the pending faces (on their pending planes), and the result is
        // combined with mode
        return ExtrudeCore(FacesToExtrude(toExtrude), amount, null, null, options ?? ModelExtrudeOptions.Default, given);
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
    /// <param name="options">The direction, both ways, a taper and the clean; null for the defaults.</param>
    /// <inheritdoc cref="Extrude(IShape, double, ModelExtrudeOptions?)"/>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
    public static Result<Part> Extrude<T>(IEnumerable<T> faces, double amount, ModelExtrudeOptions? options = null) where T : struct, IShape
    {
        ArgumentNullException.ThrowIfNull(faces);
        return Failures.Try(() => ExtrudeCore(FacesOf(Shapes(faces)), amount, null, null, options ?? ModelExtrudeOptions.Default));
    }

    /// <inheritdoc cref="Extrude{T}(IEnumerable{T}, double, ModelExtrudeOptions?)"/>
    public static Result<Part> Extrude(IEnumerable<IShape> faces, double amount, ModelExtrudeOptions? options = null)
    {
        var given = Listed(faces);
        return Failures.Try(() => ExtrudeCore(FacesOf(Shapes(given)), amount, null, null, options ?? ModelExtrudeOptions.Default, given));
    }

    // The faces of shapes given in a list: a face itself, as given, and another shape's faces, which it must have unless it's
    // empty, as for one shape
    private static List<Face> FacesOf(IEnumerable<Shape> shapes) =>
        [.. shapes.SelectMany(s => s.TryAs<Face>(out var face) ? [face] : (IEnumerable<Face>)FacesToExtrude(s))];

    internal static Part ExtrudeOrThrow(IEnumerable<Face> toExtrude, double amount, ModelExtrudeOptions? options)
    {
        ArgumentNullException.ThrowIfNull(toExtrude);
        return ExtrudeCore([.. toExtrude], amount, null, null, options ?? ModelExtrudeOptions.Default);
    }

    /// <summary>
    /// The faces of a face or sketch extruded up to a face of <paramref name="target"/>: the next or last one along each
    /// face's normal (or <see cref="ModelExtrudeOptions.Direction"/>), or with <see cref="Until.Previous"/> and
    /// <see cref="Until.First"/> the other way. <see cref="ModelExtrudeOptions.Taper"/> doesn't apply.
    /// </summary>
    /// <param name="profile">The face or sketch to extrude.</param>
    /// <param name="until">Which face of the target to extrude up to.</param>
    /// <param name="target">The object to extrude up to.</param>
    /// <param name="options">The direction, both ways and the clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> or <paramref name="target"/> is null.</exception>
    /// <exception cref="ArgumentException">
    /// A face is non-planar and no direction is given, the target is empty, or the extrusion doesn't reach it.
    /// </exception>
    /// <returns>The part, or a failure, <see cref="ModelingDiagnostics.NoFaces"/> as for the extrusion by an amount.</returns>
    public static Result<Part> Extrude(IShape profile, Until until, Shape target, ModelExtrudeOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => ExtrudeOrThrow(profile.AsShape(), until, target, options, [profile]));
    }

    internal static Part ExtrudeOrThrow(Shape toExtrude, Until until, Shape target, ModelExtrudeOptions? options, IEnumerable<IShape>? given = null)
    {
        return ExtrudeCore(FacesToExtrude(toExtrude), null, until, target, options ?? ModelExtrudeOptions.Default, given);
    }

    /// <summary>The faces of the shapes extruded up to a face of <paramref name="target"/>, as one part.</summary>
    /// <param name="faces">Faces, or shapes whose faces are extruded.</param>
    /// <param name="until">Which face of the target to extrude up to.</param>
    /// <param name="target">The object to extrude up to.</param>
    /// <param name="options">The direction, both ways and the clean; null for the defaults.</param>
    /// <inheritdoc cref="Extrude(IShape, Until, Shape, ModelExtrudeOptions?)"/>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> or <paramref name="target"/> is null.</exception>
    public static Result<Part> Extrude<T>(IEnumerable<T> faces, Until until, Shape target, ModelExtrudeOptions? options = null) where T : struct, IShape
    {
        ArgumentNullException.ThrowIfNull(faces);
        return Failures.Try(() => ExtrudeCore(FacesOf(Shapes(faces)), null, until, target, options ?? ModelExtrudeOptions.Default));
    }

    /// <inheritdoc cref="Extrude{T}(IEnumerable{T}, Until, Shape, ModelExtrudeOptions?)"/>
    public static Result<Part> Extrude(IEnumerable<IShape> faces, Until until, Shape target, ModelExtrudeOptions? options = null)
    {
        var given = Listed(faces);
        return Failures.Try(() => ExtrudeCore(FacesOf(Shapes(given)), null, until, target, options ?? ModelExtrudeOptions.Default, given));
    }

    internal static Part ExtrudeOrThrow(IEnumerable<Face> toExtrude, Until until, Shape target, ModelExtrudeOptions? options)
    {
        ArgumentNullException.ThrowIfNull(toExtrude);
        return ExtrudeCore([.. toExtrude], null, until, target, options ?? ModelExtrudeOptions.Default);
    }

    private static Part ExtrudeCore(IReadOnlyList<Face> faces, double? amount, Until? until, Shape? target, ModelExtrudeOptions options,
                                    IEnumerable<IShape>? given = null)
    {
        using var log = HistoryLog.Open();
        // The object given, so what each sub-shape was derived from is known (decision 2759); all of it is the extrusion's
        if (given is not null)
            log.Bring(given);
        var (dir, both, taper, clean) = (options.Direction, options.BothDirections, options.Taper.Degrees, options.Clean);
        // Only the direction is read, so a face's centre of mass isn't worked out
        var normals = new List<Direction3D>();
        foreach (var face in faces)
            // A non-planar face has no normal
            if (face.TryGetPlane(out _))
                normals.Add(FrameExtensions.NormalOf(face));

        if (dir is { } direction)
            // Override in the provided direction
            normals = [.. faces.Select(f => Frame3D.At(f.Center(), Axis3D.Through(f.CenterPlacement.Frame.Origin, f.CenterPlacement.Frame.XDirection).Direction, direction).ZDirection)];
        if (normals.Count != faces.Count)
            throw new ArgumentException("A direction is needed to extrude a non-planar face.", nameof(options));

        // The corners a taper rounds, the vertices named checked against the faces (decision 2923)
        var rounding = SolidExtensions.TaperRounding(options.TaperCorners, options.RoundedCorners.IsDefault ? [] : options.RoundedCorners, faces);
        var newSolids = new List<Shape>();
        for (int i = 0; i < faces.Count; i++)
        {
            var (face, normal) = (faces[i], normals[i]);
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
                        throw new ArgumentException("The target to extrude up to is empty.", nameof(target));
                    newSolids.Add(Failures.Doing(() => "extrude until", () => SolidExtensions.ExtrudeUntilCore(face, target.Value, normal * sign, until!.Value)));
                }
            }
        }

        if (both && newSolids.Count > 1)
        {
            // build123d fuses the last solid with all the others
            var last = newSolids[^1];
            newSolids = [last.Fuse(newSolids.Take(newSolids.Count - 1)).AfterSteps(newSolids)];
        }
        if (clean)
        {
            // Plain prisms line up with their profiles, and one with nothing to merge needs no clean: its record is the prism's
            bool prisms = amount is not null && taper == 0 && !both;
            newSolids = [.. newSolids.Select((s, i) => prisms && TopoUtil.NothingToCleanAfterExtruding(faces[i], normals[i]) ? s : s.Clean())];
        }

        // A taper's record is kept only where it names what became of every part of the profile: a step that rebuilds the
        // profile's edges without naming them (the loft a taper falls back on) would have them called new. Then Select.New
        // says it doesn't know, rather than give a wrong list. Who made what needs no record: all of it is the extrusion's
        var record = Recorded([.. faces], newSolids);
        if (taper != 0 && record is not null && !record.KeepsAllOf(faces.Select(f => (Shape)f), TopoUtil.MakeCompound(newSolids), everyPiece: true))
            record = null;
        return (Part)new Part(new ShapeList<Shape>(newSolids).Solids()).MadeBy(record, CreditRule.ConsumeAll, "Extrude");
    }

    // ---- loft ----

    /// <summary>
    /// A solid lofted through the sections: faces, sketches and vertices, a vertex being allowed only first or last.
    /// </summary>
    /// <remarks>
    /// Faces may have holes, which are lofted and cut away from the outer loft. When the faces have more than one hole, the
    /// holes of each section are matched to those of the one before by the assignment with the smallest total distance
    /// between wire centres. That makes the result independent of the order of the inner wires, but it is only a
    /// geometric heuristic: holes that are close together, cross paths or move a lot may be matched wrongly. Every section
    /// must have the same number of holes.
    /// </remarks>
    /// <param name="sections">The slices to loft through.</param>
    /// <param name="ruled">Join the sections with ruled surfaces.</param>
    /// <param name="clean">Remove extraneous internal structure.</param>
    /// <exception cref="ArgumentException">There are no sections, or a vertex isn't first or last.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when a section that isn't a vertex or empty has no
    /// faces (a sketch of points, a curve), saying which, carrying what it has;
    /// <see cref="ConstructionDiagnostics.LoftSectionsDiffer"/> when the sections have different numbers of holes, saying how
    /// many each has, carrying the sections' faces; <c>kerf.invalid-result</c>, carrying it, when the loft is invalid and can't be
    /// recovered.
    /// </returns>
    public static Result<Part> Loft(IEnumerable<IShape> sections, bool ruled = false, bool clean = true) => Loft<IShape>(sections, ruled, clean);

    internal static Part LoftOrThrow(IEnumerable<Shape> sections, bool ruled, bool clean, IEnumerable<IShape>? given = null)
    {
        using var log = HistoryLog.Open();
        if (given is not null)
            log.Bring(given);
        // Phase 5: in builder mode the sections default to the pending faces, and the result is combined with mode
        var sectionList = sections?.ToList() ?? [];
        if (sectionList.Count == 0)
            throw new ArgumentException("No sections provided");
        // An empty section is no section; a loft through nothing is nothing
        var inputSections = sectionList.Where(s => !s.IsEmpty).ToList();
        if (inputSections.Count == 0)
            return new Part();

        // Validate Vertex placement
        if (inputSections.Any(s => s.IsVertex()))
        {
            if (!inputSections[0].IsVertex() && !inputSections[^1].IsVertex())
                throw new ArgumentException("Vertices must be the first, last, or first and last elements");
            if (inputSections.Skip(1).SkipLast(1).Any(s => s.IsVertex()))
                throw new ArgumentException("Vertices must be the first, last, or first and last elements");
        }

        // A section that is something but has no faces (points, a curve) has nothing to loft through; left out, it would
        // leave too few sections, or loft past it silently
        for (int i = 0; i < sectionList.Count; i++)
            if (!sectionList[i].IsEmpty && !sectionList[i].IsVertex() && sectionList[i].Faces().Count == 0)
                throw Failures.NoFaces("loft through", [sectionList[i]], $"section {i + 1} of {sectionList.Count} has no faces");

        // Normalize all input into outer wires and collect the corresponding holes
        var loftSections = new List<Shape>();
        var faces = new List<Face>();
        // Each face's section, from 1, as the caller numbers them (an empty section counts, as for NoFaces above)
        var sectionOf = new List<int>();
        for (int i = 0; i < sectionList.Count; i++)
        {
            var s = sectionList[i];
            if (s.IsEmpty)
                continue;
            if (s.TryAs<Vertex>(out _))
                loftSections.Add(s);
            else
                foreach (var face in s.Faces())
                {
                    loftSections.Add(face.OuterWire().ValueOrFailure());
                    faces.Add(face);
                    sectionOf.Add(i + 1);
                }
        }

        // Sections that differ are the caller's to put right, said as a failure naming them (Swarf's request 14)
        var holeCounts = faces.Select(f => f.InnerWires().Count).ToList();
        if (holeCounts.Any(c => c != 0) && holeCounts.Distinct().Count() != 1)
        {
            var counts = string.Join(", ", holeCounts.Select((c, i) =>
                $"section {sectionOf[i]}{(sectionOf.Count(k => k == sectionOf[i]) > 1 ? $"'s face {sectionOf.Take(i + 1).Count(k => k == sectionOf[i])}" : "")} has {c}"));
            throw Failures.Expected(ConstructionDiagnostics.LoftSectionsDiffer,
                                    $"The sections have different numbers of holes ({counts}): every section must have the same number to loft through.",
                                    shapes: [.. faces.Select(f => (Shape)f)]);
        }

        // Match holes between sections by minimizing the distance between their centers. This is needed because the
        // order of inner_wires is not guaranteed to be consistent between faces.
        var holeSections = new List<List<Wire>>();
        if (holeCounts.Count > 0 && holeCounts[0] != 0)
        {
            holeSections = [.. faces[0].InnerWires().Select(w => new List<Wire> { w })];
            foreach (var face in faces.Skip(1))
            {
                var innerWires = face.InnerWires();
                double Distance(int j, int k) => (holeSections[j][^1].Center() - innerWires[k].Center()).Magnitude;
                // The first assignment (in lexicographic order) of the least total distance, as build123d's sort finds
                int[]? best = null;
                double bestQuality = double.PositiveInfinity;
                foreach (var permutation in Permutations(holeSections.Count))
                {
                    double quality = 0;
                    for (int j = 0; j < permutation.Length; j++)
                        quality += Distance(j, permutation[j]);
                    if (quality < bestQuality)
                        (bestQuality, best) = (quality, permutation);
                }
                for (int j = 0; j < best!.Length; j++)
                    holeSections[j].Add(innerWires[best[j]]);
            }
        }

        // Perform lofts: checked, but one that isn't valid is kept for the recovery below, which checks what it makes (a fold,
        // which recovery can't mend, fails at once)
        static Shape Lofted(IEnumerable<Shape> sections, bool ruled) =>
            Failures.Doing(() => "loft", () => TopoUtil.MakeLoft(sections, true, ruled, recoverable: true, forResult: true));
        ShapeHistory? loftHistory = null;
        Shape newSolid = Failures.Doing(() => "loft", () => TopoUtil.MakeLoft(loftSections, true, ruled, recoverable: true, out loftHistory, forResult: true));
        // The loft's own record (decision 2762): what each section's edges and vertices made, and each end face as the cap
        // on its wire. Kept only for a loft of faces with no holes, made valid at once: the cut of the holes' lofts and the
        // recovery below rebuild what it names, so then it keeps none, and what it made is unrecorded
        bool recorded = holeSections.Count == 0 && newSolid.IsValid && faces.Count == loftSections.Count && loftHistory is not null;
        if (recorded)
            newSolid = newSolid.MadeBy(LoftRecord(faces, loftHistory!, newSolid));
        if (holeSections.Count > 0)
            newSolid = newSolid.Cut(holeSections.Select(holes => Lofted(holes.Select(w => (Shape)w), ruled)));

        // Try to recover an invalid loft
        if (!newSolid.IsValid)
        {
            Shape unrecovered = newSolid;
            try
            {
                var recoveryFaces = newSolid.Faces().Concat(loftSections.Where(w => w.IsWire()).Select(w => FaceExtensions.MakeFromWires((Wire)w, null, null)));
                newSolid = SolidExtensions.MakeSolid(ShellExtensions.MakeFromFaces(recoveryFaces.ToList(), Constants.Tolerance));
                if (clean)
                    newSolid = newSolid.Clean();
                if (!newSolid.IsValid)
                    throw new ArgumentException("Recovery failed");
            }
            catch (Exception e) when (e is not OperationCanceledException and not OutOfMemoryException)
            {
                // Kerf: running out of memory isn't a recovery that failed (decision 1943)
                throw Failures.Invalid(unrecovered, unrecovered.Validate(), "The loft's result", "It couldn't be recovered.");
            }
        }

        if (clean)
            newSolid = newSolid.Clean();

        var record = recorded ? Recorded([.. faces], [newSolid]) : null;
        // The record must say where every part of the end faces went, as caps, or it is dropped (decision 2763's guard),
        // and the loft keeps the record from nothing it always had
        if (record is not null && !record.KeepsAllOf(new[] { faces[0], faces[^1] }.Distinct().Select(f => (Shape)f), newSolid, everyPiece: true))
            record = null;
        // Dropped: as before, a cleaned loft's record starts from nothing, and an unclean one has none
        record ??= clean ? ModelHistory.FromHistory(newSolid.History?.ToHistory()) : null;
        return (Part)new Part([newSolid]).MadeBy(record, CreditRule.ConsumeAll, "Loft");
    }

    // A loft's record (decision 2762): the kernel's answers for each section's edges and vertices (the sides each edge's
    // column made, the edges along each vertex's), with what it rebuilds and names nowhere named from those: a section's
    // edge is the edge of a side it made that isn't an edge along and whose ends are its own ends, or, split to match another
    // section's corners, the edges of its sides lying on it; a vertex, the end of an edge along it made that is at it; an end
    // face, the cap bounded by exactly its edges so found. The positions are a check of what the record names, not a search:
    // what isn't found exactly is left unnamed, and where that leaves an end face's part unnamed the record is dropped
    private static ModelHistory LoftRecord(List<Face> faces, ShapeHistory history, Shape result)
    {
        var record = ModelHistory.FromAlgorithm(s => history.Modified(s), s => history.Generated(s), faces.Select(f => (Shape)f), result);
        var along = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var face in faces)
            foreach (var vertex in face.Vertices())
                along.UnionWith(history.Generated(vertex).Where(g => g.IsEdge()));
        var images = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        var split = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        foreach (var face in faces)
        {
            foreach (var vertex in face.Vertices())
            {
                var at = vertex.Point;
                var found = history.Generated(vertex).Where(g => g.IsEdge()).SelectMany(e => e.Vertices())
                                   .Where(v => v.Point.DistanceTo(at) <= Near(vertex, v)).Select(v => (Shape)v).Distinct(ShapeComparer.Same).ToList();
                if (found.Count == 1 && !found[0].IsSame(vertex))
                    images[vertex] = found[0];
            }
            foreach (var edge in face.Edges())
            {
                var ends = edge.Vertices().Select(v => v.Point).ToList();
                var found = history.Generated(edge).Where(f => f.IsFace()).SelectMany(f => f.Edges()).Where(e => !along.Contains(e) && !e.IsDegenerate)
                                   .Where(e => e.Vertices().Count == ends.Count && e.Vertices().All(v => ends.Any(p => p.DistanceTo(v.Point) <= Near(edge, v))))
                                   .Select(e => (Shape)e).Distinct(ShapeComparer.Same).ToList();
                if (found.Count == 1 && !found[0].IsSame(edge))
                {
                    images[edge] = found[0];
                    continue;
                }
                // Split where the loft matched another section's corners (a circle lofted to a square): its pieces, each an
                // edge of a side it made, not along, lying on it at both ends and between
                var pieces = history.Generated(edge).Where(f => f.IsFace()).SelectMany(f => f.Edges()).Where(e => !along.Contains(e) && !e.IsDegenerate)
                                    .Where(e => new[] { 0.0, 0.5, 1.0 }.All(t => edge.DistanceTo(e.PositionAt(t)) <= Near(edge, e.Vertices()[0])))
                                    .Select(e => (Shape)e).Distinct(ShapeComparer.Same).ToList();
                if (found.Count == 0 && pieces.Count > 1)
                    split[edge] = pieces;
            }
        }
        foreach (var (from, to) in images)
            record = record.WithModified(from, to);
        foreach (var (from, to) in split)
            foreach (var piece in to)
                record = record.WithModified(from, piece);
        var resultFaces = result.Faces();
        foreach (var face in new[] { faces[0], faces[^1] }.Distinct())
        {
            var bound = face.Edges().SelectMany(e => images.TryGetValue(e, out var image) ? [image] : split.TryGetValue(e, out var pieces) ? pieces : [(Shape)e])
                            .ToHashSet(ShapeComparer.Same);
            var caps = resultFaces.Where(f => f.Edges().Count == bound.Count && f.Edges().All(e => bound.Contains(e))).Select(f => (Shape)f).ToList();
            if (caps.Count == 1 && !caps[0].IsSame(face))
                record = record.WithModified(face, caps[0]);
        }
        return record;

        // How near a rebuilt end must be to the section's: the section's vertex's or edge's tolerance, the rebuilt vertex's, and
        // ten times the modelling one
        static double Near(Shape a, Vertex b) => (a.TryAs(out Vertex av) ? av.Tolerance : ((Edge)a).Tolerance) + b.Tolerance + 10 * Constants.Tolerance;
    }

    /// <summary>The permutations of 0 … n - 1 in lexicographic order, as Python's <c>itertools.permutations</c>.</summary>
    private static IEnumerable<int[]> Permutations(int n)
    {
        var current = Enumerable.Range(0, n).ToArray();
        while (true)
        {
            yield return (int[])current.Clone();
            // The next permutation in lexicographic order
            int i = n - 2;
            while (i >= 0 && current[i] >= current[i + 1])
                i--;
            if (i < 0)
                yield break;
            int j = n - 1;
            while (current[j] <= current[i])
                j--;
            (current[i], current[j]) = (current[j], current[i]);
            Array.Reverse(current, i + 1, n - i - 1);
        }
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
            throw new ArgumentException("The X direction is perpendicular to the projection direction.");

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
            var revolved = Failures.Get(section.Revolve(axis, angle, copyProfile: true), () => "revolve");
            return ((Solid)revolved.Shape).MadeFrom(revolved.History, [section]);
        });

    /// <summary>
    /// The faces of the profiles revolved through <paramref name="angle"/> about <paramref name="axis"/>. The axis is
    /// usually in the plane of the profile, but needn't be. A whole number of turns is a full one.
    /// </summary>
    /// <param name="profiles">Faces, or shapes whose faces are revolved.</param>
    /// <param name="axis">The axis to revolve about.</param>
    /// <param name="angle">The arc to revolve through; null for a full turn, 360° (2π radians).</param>
    /// <param name="options">The clean; null for the defaults.</param>
    /// <exception cref="ArgumentException">No profiles are given, or the arc is zero.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when the profiles have no faces but aren't all
    /// empty (a sketch of points, a curve), carrying what they have.
    /// </returns>
    public static Result<Part> Revolve<T>(IEnumerable<T> profiles, Axis3D axis, Angle? angle = null, ModelRevolveOptions? options = null) where T : struct, IShape =>
        Failures.Try(() => RevolveOrThrow(Shapes(profiles), axis, (angle?.Degrees ?? 360.0), (options ?? ModelRevolveOptions.Default).Clean));

    internal static Part RevolveOrThrow(IEnumerable<Shape> profiles, Axis3D axis, double revolutionArc, bool clean, IEnumerable<IShape>? given = null)
    {
        using var log = HistoryLog.Open();
        if (given is not null)
            log.Bring(given);
        // Phase 5: in builder mode the profiles default to the pending faces, and the result is combined with mode
        var profileList = profiles?.ToList() ?? [];

        // A zero arc makes nothing: a whole number of turns makes one full turn, but it isn't one
        if (revolutionArc == 0)
            throw new ArgumentException("A revolve of no arc makes nothing.", nameof(revolutionArc));
        // Make sure we account for users specifying angles larger than 360 degrees
        double sign = revolutionArc >= 0 ? 1 : -1;
        var angle = Numerics.FloorMod(revolutionArc, sign * 360.0);
        angle = angle == 0 ? sign * 360.0 : angle;

        if (profileList.Count == 0)
            throw new ArgumentException("No profiles provided");
        var profileFaces = new ShapeList<Shape>(profileList).Faces();
        // Profiles that are something but have no faces (points, a curve) would revolve to nothing
        if (profileFaces.Count == 0 && profileList.Any(p => !p.IsEmpty))
            throw Failures.NoFaces("revolve", profileList);

        var newSolids = profileFaces.Select(p => (Shape)RevolvedSolid(p, Angle.FromDegrees(angle), axis)).ToList();
        if (clean)
            newSolids = [.. newSolids.Select(s => s.Clean())];

        return (Part)new Part(newSolids).MadeBy(Recorded([.. profileFaces], newSolids), CreditRule.ConsumeAll, "Revolve");
    }

    /// <summary>
    /// The faces of the profile revolved through <paramref name="angle"/> about <paramref name="axis"/>. The axis is usually
    /// in the plane of the profile, but needn't be. A whole number of turns is a full one.
    /// </summary>
    /// <param name="profile">A face or sketch, or a shape whose faces are revolved.</param>
    /// <param name="axis">The axis to revolve about.</param>
    /// <param name="angle">The arc to revolve through; null for a full turn, 360° (2π radians).</param>
    /// <param name="options">The clean; null for the defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="profile"/> is null.</exception>
    /// <exception cref="ArgumentException">The arc is zero.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when the profile has no faces but isn't empty (a
    /// sketch of points, a curve), carrying what it has.
    /// </returns>
    public static Result<Part> Revolve(IShape profile, Axis3D axis, Angle? angle = null, ModelRevolveOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(profile);
        return Failures.Try(() => RevolveOrThrow([profile.AsShape()], axis, (angle?.Degrees ?? 360.0), (options ?? ModelRevolveOptions.Default).Clean, [profile]));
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
        ArgumentNullException.ThrowIfNull(planes);
        return Failures.Try(() => SectionOrThrow(shape, planes, height, clean));
    }

    private static Sketch SectionOrThrow(Shape obj, IEnumerable<Frame3D> sectionBy, double height, bool clean)
    {
        // Phase 5: in builder mode the object defaults to the builder's part and the planes to its workplanes

        var bbox = obj.BoxWithWarnings(optimal: false);
        // Nothing has no section: the planes would be faces of no size, which aren't valid (decision 2029)
        if (bbox.IsEmpty)
            return new Sketch();
        var maxSize = new[] { bbox.Minimum.X, bbox.Minimum.Y, bbox.Minimum.Z, bbox.Maximum.X, bbox.Maximum.Y, bbox.Maximum.Z }.Max(Math.Abs) + bbox.Diagonal;
        // A point at the origin would make planes of no size too
        maxSize = Math.Max(maxSize, 1.0);

        var planes = sectionBy.Select(plane =>
            ShapeBuilders.RectangleFace(2 * maxSize, 2 * maxSize, Frame3D.At(plane.Origin + plane.ZDirection * height, zDirection: plane.ZDirection)));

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
    /// says which way is up.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="sheet"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="amount"/> is zero or not a number.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.NoFaces"/> when <paramref name="sheet"/> has no faces but
    /// isn't empty, carrying what it has.
    /// </returns>
    public static Result<Part> Thicken(IShape sheet, double amount, ModelThickenOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        // A thickness of nothing, or not a number, is misuse, checked first as Hollow checks it
        if (!double.IsFinite(amount) || amount == 0)
            throw new ArgumentOutOfRangeException(nameof(amount), amount, "A thickness must be a non-zero number.");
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
        ArgumentNullException.ThrowIfNull(faces);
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
            throw new ArgumentOutOfRangeException(nameof(amount), amount, "A thickness must be a non-zero number.");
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
        ArgumentNullException.ThrowIfNull(toThicken);
        return ThickenCore([.. toThicken], amount, options ?? ModelThickenOptions.Default);
    }

    private static Part ThickenCore(IReadOnlyList<Face> faces, double amount, ModelThickenOptions options, IEnumerable<IShape>? given = null)
    {
        using var log = HistoryLog.Open();
        if (given is not null)
            log.Bring(given);
        var (normalOverride, both, clean) = (options.NormalOverride, options.BothDirections, options.Clean);
        var newSolids = new List<Shape>();
        foreach (var face in faces)
        {
            var faceNormal = normalOverride ?? face.NormalAt();
            foreach (var sign in both ? new[] { 1, -1 } : [1])
                newSolids.Add(double.IsFinite(amount) && amount != 0
                    ? Failures.Doing(() => "thicken", () => SolidExtensions.ThickenCore(face, amount, faceNormal * sign))
                    : throw new ArgumentOutOfRangeException(nameof(amount), amount, "A thickness must be a non-zero number."));
        }
        if (newSolids.Count > 1)
            newSolids = [newSolids[0].Fuse(newSolids.Skip(1)).AfterSteps(newSolids)];
        if (clean)
            newSolids = [.. newSolids.Select(s => s.Clean())];
        // Each face is kept as one side of its solid, the far side generated from it and the walls from its edges: a record
        // that doesn't say where a face, edge or vertex went would call its kept self new, so it is dropped and Select.New
        // says it doesn't know (decision 2763). Thickened both ways, the face is inside and goes, so that is unknown too
        var record = Recorded([.. faces], newSolids);
        if (record is not null && !record.KeepsAllOf(faces.Select(f => (Shape)f), TopoUtil.MakeCompound(newSolids), everyPiece: true))
            record = null;
        // The walls, which the kernel's record names nowhere, named from what it does name (decision 2759)
        record = record?.NamingWalls(faces, TopoUtil.MakeCompound(newSolids));
        // Everything thickened is the thickening's own, whatever its record says: the faces are consumed
        return (Part)new Part(newSolids).MadeBy(record, CreditRule.ConsumeAll, "Thicken");
    }
}
