// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Offsets;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Kerf.Engine;

namespace Kerf.Offsets;

/// <summary>How a 3D offset is built (OCCT's <c>BRepOffset_MakeOffset</c>).</summary>
public sealed record OffsetOptions
{
    /// <summary>Check the result, and fail with <c>result.invalid</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: arc joins, only adjacent faces intersected.</summary>
    public static OffsetOptions Default { get; } = new();

    /// <summary>The coincidence tolerance.</summary>
    public double Tolerance { get; init; } = 1e-4;

    // No mode and no removal of self-intersections: OCCT's offset takes both and uses neither (it builds only the skin, a
    // side of the shape, and removes nothing), so an option for either could only give something other than what was asked

    /// <summary>How the gaps between the offset faces are filled: arcs (pipes and spheres), or by extending and
    /// intersecting them. <see cref="JoinKind.Tangent"/> is refused (<see cref="OffsetOperations.JoinRefused"/>), and a value
    /// that isn't one of <see cref="JoinKind"/>'s throws <see cref="ArgumentOutOfRangeException"/>.</summary>
    public JoinKind Join { get; init; } = JoinKind.Arc;

    /// <summary>Intersect every pair of offset faces, not only adjacent ones.</summary>
    public bool Intersection { get; init; }

    /// <summary>Remove internal edges from the result.</summary>
    public bool RemoveInternalEdges { get; init; }
}

/// <summary>How a planar wire or face is offset in its plane (OCCT's <c>BRepOffsetAPI_MakeOffset</c>).</summary>
public sealed record Offset2DOptions
{
    /// <summary>Check the result, and fail with <c>result.invalid</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: arc joins, closed result.</summary>
    public static Offset2DOptions Default { get; } = new();

    /// <summary>How the corners are joined: arcs, or by extending and intersecting the edges. <see cref="JoinKind.Tangent"/>
    /// is refused (<see cref="OffsetOperations.JoinRefused"/>), and a value that isn't one of <see cref="JoinKind"/>'s throws
    /// <see cref="ArgumentOutOfRangeException"/>.</summary>
    public JoinKind Join { get; init; } = JoinKind.Arc;

    /// <summary>For an open wire: offset it on one side only, open, rather than around it.</summary>
    public bool Open { get; init; }
}

/// <summary>
/// Offsets (docs/api/offsets-features.md; OCCT's <c>BRepOffset</c> and <c>BRepOffsetAPI</c>), as static methods and
/// extension members: <c>OffsetOperations.Hollow(box, [top], -2)</c> or <c>box.Hollow([top], -2)</c>. A failure is the
/// engine's <c>BRepOffset_Error</c> as a diagnostic (<c>offset.c0-geometry</c>…).
/// </summary>
public static class OffsetOperations
{
    /// <summary>The offset failed without saying why: <c>offset.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("offset.failed");

    /// <summary>A warning: with round joins an offset or a hollow solid came out wrong at an apex, so it was made with mitred
    /// joins instead, which passed its checks: <c>offset.join-changed</c>.</summary>
    public static DiagnosticCode JoinChanged { get; } = new("offset.join-changed");

    /// <summary>
    /// A warning: an offset in the plane is near its distance, not exact, as a polyline stood in for an edge (not a line or a
    /// circle) bending tighter than the distance on the side offset to: <c>offset.approximate</c>. Its values are
    /// <c>largest</c>, the furthest a point of the offset was measured from its distance, <c>distance</c>, and
    /// <c>deflection</c>, the polyline's: a thousandth of the distance, or a hundredth where that finer polyline failed.
    /// </summary>
    public static DiagnosticCode Approximate { get; } = new("offset.approximate");

    /// <summary>The distance passes a centre a face curves about, where its offset turns inside out: a face thickened towards
    /// its axis or centre by its radius or more (the message says the most that fits), or an offset or wall that still holds
    /// such a face, carrying it: <c>offset.too-large</c>. A face thickened carries the radius as its
    /// <see cref="DiagnosticValue.Limit"/> where the surface's own geometry gives it (thickening is refused past it, and builds
    /// under it), and as its <see cref="DiagnosticValue.Bound"/> where only a freeform face's samples do. An offset or wall
    /// carries no size: the face could rightly have gone, as a rounded box's edges do, so the radius is where that face turns
    /// inside out, not where the operation stops working.</summary>
    public static DiagnosticCode TooLarge { get; } = new("offset.too-large");

    /// <summary>
    /// Faces moved inwards meet the faces facing them across the solid, or come within a hundredth of it, so nothing (or too
    /// little to make) is left between them: a wall as thick as half the gap between two opposite planar faces, or the whole
    /// gap from a face to an opening facing it, or a solid shrunk that far: <c>offset.faces-meet</c>. The failure of an offset,
    /// thick or hollow solid inwards that was wrong or made nothing, where two such faces are found; it names them. Where the
    /// whole solid lies between their planes, so nothing is left past where they meet, it carries that distance: as its
    /// <see cref="DiagnosticValue.Limit"/> where the geometry proves every smaller distance leaves a solid (an offset, not a wall,
    /// of a convex solid of flat faces that holds a ball of that radius halfway between the two), otherwise as its
    /// <see cref="DiagnosticValue.Bound"/>. Where the solid goes on past them, it carries no size. It is the first error ahead of
    /// a result found wrong or of <see cref="Failed"/>; after any other failure the kernel reported, which stays first.
    /// </summary>
    public static DiagnosticCode FacesMeet { get; } = new("offset.faces-meet");

    /// <summary>
    /// The result left out a face's offset, or lost material an offset keeps: <c>offset.face-left-out</c>. Moved inwards it
    /// keeps material nearer a face of the input than the distance, which that face's offset takes away, or lacks material
    /// further than the distance from every face, which an offset keeps; moved outwards it lacks material within the distance
    /// of a face, which the offset covers; a wall or a thickened face or shell has a face of its own within its thickness of
    /// a face, or lacks one of the input's, or has material just behind a face. It names those faces of the input (and, for an
    /// offset, edges between two of them), carries what was made, and gives no size. Found at points of each face (and edge)
    /// carried along the normal (<see cref="OffsetVolumes.CheckFaces"/> says how), so a face that rightly goes (a rounded edge
    /// offset past its radius) isn't named: a failure is a proof, a pass proves nothing beyond those points.
    /// <c>offset.faces-meet</c> goes ahead of it where two flat faces have met.
    /// </summary>
    public static DiagnosticCode FaceLeftOut { get; } = new("offset.face-left-out");

    /// <summary>
    /// A warning that the result of an offset, wall or thickening couldn't be checked for a face's offset left out
    /// (<see cref="FaceLeftOut"/>), and why: the distance is too small beside the faces' tolerances, or no point of the input's
    /// faces could be tried: <c>offset.unverified</c>. The result passed every other check; this one says nothing of it.
    /// </summary>
    public static DiagnosticCode Unverified { get; } = new("offset.unverified");

    /// <summary>
    /// The join given isn't one an offset builds: <c>offset.join-refused</c>. Offsets join with <see cref="JoinKind.Arc"/> or
    /// <see cref="JoinKind.Intersection"/>; <see cref="JoinKind.Tangent"/>, which OCCT names but never built, is refused by
    /// every offset, thick or hollow solid, thickening and offset in the plane, and by <see cref="OffsetVolumes"/>' checks,
    /// before anything is made (decision 3205).
    /// </summary>
    public static DiagnosticCode JoinRefused { get; } = new("offset.join-refused");

    /// <summary>
    /// A face or shell thickened across the apex of a cone it comes to came out wrong, reaching further from the face than its
    /// geometry allows, built whole and again with each such cone split in two halves along it: <c>offset.cone-apex</c>. It
    /// names the conical face whose axis the result ran along, says where its apex is, and always carries what was made. With
    /// mitred joins OCCT's offset can't close a whole turn of a cone at its own tip (it left the offset cone open past it,
    /// reaching the whole space), but builds each half, so the thickening is built in halves and their history carried back;
    /// this is the failure where that too comes out wrong (decision 6801; Swarf's request 68).
    /// </summary>
    public static DiagnosticCode ConeApex { get; } = new("offset.cone-apex");

    private static readonly Diagnostic Failure = Diagnostic.Error(Failed, "The offset couldn't be built.");

    /// <summary>
    /// The failure for the tangent join, which no offset builds, or null for <see cref="JoinKind.Arc"/> and
    /// <see cref="JoinKind.Intersection"/>.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="join"/> isn't a value of <see cref="JoinKind"/>: misuse,
    /// not a choice a caller could have made.</exception>
    internal static Diagnostic? Refused(JoinKind join, string paramName = "options") => join switch
    {
        JoinKind.Arc or JoinKind.Intersection => null,
        JoinKind.Tangent => Diagnostic.Error(JoinRefused,
            "The tangent join isn't one an offset builds: OCCT names it but never built it. Join with JoinKind.Arc (rounded) or JoinKind.Intersection (sharp)."),
        _ => throw new KernelArgumentOutOfRangeException(paramName, join, "The join must be JoinKind.Arc or JoinKind.Intersection."),
    };

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>Every face of the shape moved by <paramref name="distance"/> along its normal (outwards when
        /// positive), the gaps joined.</summary>
        public Result<Built<Shape>> Offset(double distance, OffsetOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            options ??= OffsetOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            NonZero(distance, nameof(distance));
            if (Refused(options.Join) is { } refused)
            {
                return Result<Built<Shape>>.Failure([refused]);
            }
            if (Reflected(s) is { } reflected)
            {
                return Result<Built<Shape>>.Failure([reflected]);
            }
            return Checked(s, distance, options, "The offset's result", [], isWall: false, reversed: false,
                           (o, p) => OffsetShape(s, distance, o, p, cancellationToken), progress, cancellationToken);
        }

        /// <summary>A face or shell made a solid of <paramref name="thickness"/> (along its normal when positive).</summary>
        public Result<Built<Solid>> Thicken(double thickness, OffsetOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            options ??= OffsetOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            if (s.Type is not (ShapeType.Face or ShapeType.Shell))
            {
                throw new KernelArgumentException($"Only a face or a shell can be thickened, not a {s.Type}.", nameof(shape));
            }
            NonZero(thickness, nameof(thickness));
            if (Refused(options.Join) is { } refused)
            {
                return Result<Built<Solid>>.Failure([refused]);
            }
            if (Reflected(s) is { } reflected)
            {
                return Result<Built<Solid>>.Failure([reflected]);
            }
            // One face is refused at or past a centre it curves about, before OCCT turns its offset inside out (decision 2578);
            // but a cone's side that comes to its apex, thickened towards its axis, is built in two halves as it is outwards,
            // checked as any thickening is, and refused only where that fails or comes out wrong (decision 6804)
            var faces = s.AllFaces();
            if (options.CheckResult && faces.Length == 1 && OffsetLimits.Thickening(faces[0], thickness) is { } tooLarge)
            {
                if (!OffsetLimits.PointedTowardsItsAxis(faces[0], thickness))
                {
                    return Result<Built<Solid>>.Failure([tooLarge]);
                }
                if (OffsetLimits.PointedPastItsWideEnd(faces[0], thickness) is { } pastWideEnd)
                {
                    return Result<Built<Solid>>.Failure([pastWideEnd]);
                }
                // Not tried whole: a whole turn is what OCCT can't close at the tip, and part of a turn (half a cone) came out
                // cut at the plane through the axis, without what its normals reach across it (offset.face-left-out)
                return SplitAtApexes(s, thickness, options, cancellationToken) is { } split
                    ? split
                    : Result<Built<Solid>>.Failure([OffsetLimits.PointedRefused(faces[0])]);
            }
            return Thickened(s, thickness, options, progress, cancellationToken, splitAtApexes: true);
        }

        /// <summary>
        /// The shape made a thick solid: its faces offset by <paramref name="thickness"/> with <paramref name="openings"/>
        /// (its own faces) left open (OCCT's <c>BRepOffsetAPI_MakeThickSolid</c>): <c>Hollow</c> for any shape, the result
        /// whatever OCCT makes. With no openings it's the offset, turned inside out when <paramref name="thickness"/> is positive,
        /// as OCCT has it. Of a solid it's checked and retried as <c>Offset</c> and <c>Hollow</c> are (decisions 1918 and 1938).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null, or an opening isn't one of its faces.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="thickness"/> is zero.</exception>
        public Result<Built<Shape>> ThickSolid(IEnumerable<Face> openings, double thickness, OffsetOptions? options = null,
                                               IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(openings);
            options ??= OffsetOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            NonZero(thickness, nameof(thickness));
            if (Refused(options.Join) is { } refused)
            {
                return Result<Built<Shape>>.Failure([refused]);
            }
            if (Reflected(s) is { } reflected)
            {
                return Result<Built<Shape>>.Failure([reflected]);
            }
            NCollection_List<Shape> faces = Openings(s, openings);
            // With no openings it's the offset, turned inside out when outwards (OCCT's MakeThickSolid); with them, a wall
            return Checked(s, thickness, options, "The thick solid", [.. faces.Select(static f => (Face)f)], isWall: !faces.IsEmpty(), reversed: faces.IsEmpty() && thickness > 0,
                           (o, p) => Thick<Shape>(s, faces, thickness, o, "The thick solid", p, cancellationToken), progress, cancellationToken);
        }

        /// <summary>A planar wire or face offset by <paramref name="distance"/> in its plane (outwards when positive).</summary>
        public Result<Built<Shape>> Offset2D(double distance, Offset2DOptions? options = null)
        {
            options ??= Offset2DOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            if (s.Type is not (ShapeType.Wire or ShapeType.Face))
            {
                throw new KernelArgumentException($"Only a wire or a face can be offset in its plane, not a {s.Type}.", nameof(shape));
            }
            if (Refused(options.Join) is { } refused)
            {
                return Result<Built<Shape>>.Failure([refused]);
            }
            return EngineOperation.Run<Shape>(range =>
            {
                MakeWireOffset offset = s.Type == ShapeType.Face
                    ? new MakeWireOffset((Face)s, options.Join, options.Open)
                    : new MakeWireOffset((Wire)s, options.Join, options.Open);
                offset.Perform(distance);
                return StoodIn(MakerOutcome.Done(offset, [s], () => Refused(offset) ?? Diagnostic.Error(new DiagnosticCode("offset.not-planar"),
                    "The offset in the plane couldn't be built: the shape may not be planar, or the distance too large.")), offset, distance);
            }, Failure, checkedAs: options.CheckResult ? "The offset's result" : null);
        }
    }

    extension(Wire wire)
    {
        /// <summary>
        /// The wire offset by <paramref name="distance"/> in the plane of <paramref name="plane"/> (a planar face), which a
        /// straight wire needs, having no plane of its own (OCCT's <c>BRepOffsetAPI_MakeOffset</c> on the face's spine, the
        /// wire added).
        /// </summary>
        /// <exception cref="ArgumentException">The wire or the face is null.</exception>
        public Result<Built<Shape>> Offset2D(double distance, Face plane, Offset2DOptions? options = null)
        {
            options ??= Offset2DOptions.Default;
            Wire w = wire;
            MakerOutcome.NotNull(w, nameof(wire));
            MakerOutcome.NotNull(plane, nameof(plane));
            if (Refused(options.Join) is { } refused)
            {
                return Result<Built<Shape>>.Failure([refused]);
            }
            return EngineOperation.Run<Shape>(range =>
            {
                var offset = new MakeWireOffset();
                offset.Init(plane, options.Join, options.Open);
                offset.AddWire(w);
                offset.Perform(distance);
                return StoodIn(MakerOutcome.Done(offset, [w], () => Refused(offset) ?? Diagnostic.Error(new DiagnosticCode("offset.not-planar"),
                    "The offset in the plane couldn't be built: the distance may be too large.")), offset, distance);
            }, Failure, checkedAs: options.CheckResult ? "The offset's result" : null);
        }
    }

    // The outcome with the warning Approximate, where a polyline stood in for edges bending tighter than the distance: the
    // offset is right to a part in a thousand of the distance, or a hundred, and not exact, which a caller must be told
    // (decision 1980 and this branch's) until the exact offset is made there
    private static EngineOutcome StoodIn(EngineOutcome outcome, MakeWireOffset offset, double distance)
    {
        if (!outcome.IsDone || offset.StoodIn is not { } stood)
        {
            return outcome;
        }

        double d = Math.Abs(distance);
        string message = FormattableString.Invariant(
            $"The offset in the plane is near its distance, not exact: where an edge bends tighter than {d:G6}, the distance, a polyline stands in for it, so the offset there is up to {stood.Deviation:G3} from its distance ({100 * stood.Deviation / d:G2}% of it). Kerf doesn't yet make the exact offset past a curve's tightest bend.");
        Diagnostic warning = Diagnostic.Warning(Approximate, message)
            .WithValue("largest", stood.Deviation).WithValue("distance", d).WithValue("deflection", stood.Deflection);
        return outcome with { Warnings = [warning] };
    }

    // Why the planar offset refused the parallel it made (not at its distance, or crossing itself), or null
    private static Diagnostic? Refused(MakeWireOffset offset) =>
        offset.RefusedBecause is { } why ? Diagnostic.Error(new DiagnosticCode(why.Code), why.Message) : null;

    extension(Solid solid)
    {
        /// <summary>A hollow solid: the faces <paramref name="openings"/> removed, the rest made a wall of
        /// <paramref name="thickness"/> (inwards when negative; OCCT's thick solid).</summary>
        public Result<Built<Solid>> Hollow(IEnumerable<Face> openings, double thickness, OffsetOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(openings);
            options ??= OffsetOptions.Default;
            Solid s = solid;
            MakerOutcome.NotNull(s, nameof(solid));
            NonZero(thickness, nameof(thickness));
            if (Refused(options.Join) is { } refused)
            {
                return Result<Built<Solid>>.Failure([refused]);
            }
            if (Reflected(s) is { } reflected)
            {
                return Result<Built<Solid>>.Failure([reflected]);
            }
            var faces = new NCollection_List<Shape>();
            foreach (Face face in openings)
            {
                MakerOutcome.NotNull(face, nameof(openings));
                if (!s.AllFaces().Any(f => f.IsSame(face)))
                {
                    throw new KernelArgumentException("An opening isn't one of the solid's faces.", nameof(openings));
                }
                faces.Append(face);
            }
            return Checked(s, thickness, options, "The hollow solid", [.. faces.Select(static f => (Face)f)], isWall: true, reversed: false,
                           (o, p) => Thick<Solid>(s, faces, thickness, o, "The hollow solid", p, cancellationToken), progress, cancellationToken);
        }
    }

    // Decision 1918's check of size and decision 1938's retry with mitres, for every offset of a solid: what build makes with the
    // options, checked unless they say not to, and made again with mitred joins if round ones failed at an apex. The retry counts
    // only if it passes every check the first had; otherwise the first failure stands, holding its shape. Reversed: the result
    // is the offset turned inside out, so it's checked the right way out.
    private static Result<Built<T>> Checked<T>(Shape input, double distance, OffsetOptions options, string what, Face[] openings, bool isWall, bool reversed,
                                               Func<OffsetOptions, IProgress<double>?, Result<Built<T>>> build,
                                               IProgress<double>? progress, CancellationToken cancellationToken)
        where T : struct, IShape<T>
    {
        Result<Built<T>> made = build(options, progress);
        if (!options.CheckResult)
        {
            return made;
        }
        Diagnostic? wrong = null, unverified = null;
        if (made.TryGetValue(out Built<T>? built) && (wrong = Wrong(built, options.Join, out unverified)) is null)
        {
            return unverified is null ? made : Result<Built<T>>.Success(built, [.. made.Diagnostics, unverified]);
        }
        if (MitredInstead(input, options, cancellationToken) is { } mitred
            && build(mitred, null) is var retried
            && retried.TryGetValue(out Built<T>? other)
            && Wrong(other, mitred.Join, out Diagnostic? otherUnverified) is null)
        {
            return Result<Built<T>>.Success(other, [.. retried.Diagnostics, JoinWarning(wrong ?? made.Error!), .. Warned(otherUnverified)]);
        }
        // Opposite faces moved inwards until they meet say why, where the measure that found it wrong (or nothing made) doesn't
        // (Swarf's request 14); a face moved past its centre keeps its own account
        if (wrong is not { } known || known.Code == DiagnosticCode.InvalidResult || known.Code == FaceLeftOut)
        {
            if (OffsetLimits.FacesMeet(input, openings, distance, what, isWall, cancellationToken) is { } meet)
            {
                if (wrong is not null)
                {
                    return Result<Built<T>>.Invalid(built!, [meet, wrong, .. made.Diagnostics]);
                }
                // A result the validity check refused still carries what was made
                return made.TryGetInvalid(out Built<T>? invalid)
                    ? Result<Built<T>>.Invalid(invalid, FacesMeetPlaced(meet, made.Diagnostics))
                    : Result<Built<T>>.Failure(FacesMeetPlaced(meet, made.Diagnostics));
            }
        }
        return wrong is null ? made : Result<Built<T>>.Invalid(built!, wrong, made.Diagnostics);

        // The error if the result is wrong, or null, with the warning if it couldn't be checked for a face left out. That check
        // is of solids: the offset of a face or shell is a face or shell, with no inside to check
        Diagnostic? Wrong(Built<T> result, JoinKind join, out Diagnostic? notChecked)
        {
            notChecked = null;
            Shape shape = result.Shape.AsShape();
            Shape outward = reversed ? shape.Reversed() : shape;
            if ((OffsetVolumes.Check(input, distance, join, outward, what, isWall)
                 ?? OffsetLimits.Remains(input, distance, shape, Images(result.History), what)) is { } wrongBefore)
            {
                return wrongBefore;
            }
            if (input.AllSolids().Length == 0)
            {
                return null;
            }
            // Across a cone's apex OCCT's offset can run the offset cone on past a face it should meet, to its own tip: a valid
            // solid whose faces cross, of a size the checks above pass (a rounded taper offset 0.3 whole, mitred: 741.07 for
            // 738.19). So where the input has such an apex, the result's faces must not cross (decision 6803)
            if (HasApex(input) && new global::Kerf.Engine.Booleans.Api.Check(outward, bTestSE: false, bTestSI: true) is { IsValid: false })
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult,
                                        $"{what} is wrong: its faces cross each other where an offset cone runs on towards its apex.");
            }
            Diagnostic? reach = OffsetReach.Check(input, distance, join, outward, openings, isWall ? OffsetReach.Kind.Wall : OffsetReach.Kind.Offset,
                                                  what, cancellationToken);
            if (reach is { IsError: false })
            {
                notChecked = reach;
                return null;
            }
            return reach;
        }
    }

    private static ImmutableArray<Diagnostic> Warned(Diagnostic? warning) => warning is null ? [] : [warning];

    /// <summary>
    /// <paramref name="meet"/> among what a build that failed <paramref name="reported"/>: first only ahead of a failure that
    /// says no more than that nothing was made (<see cref="Failed"/>: no shape, not done, or an unknown error) or that what was
    /// made isn't valid (<c>result.invalid</c>, Kerf's own check, as for a result found wrong); any other status the kernel
    /// gave says more, and stays the first error, this after it.
    /// </summary>
    internal static ImmutableArray<Diagnostic> FacesMeetPlaced(Diagnostic meet, ImmutableArray<Diagnostic> reported) =>
        reported.FirstOrDefault(static d => d.IsError) is not { } first || first.Code == Failed || first.Code == DiagnosticCode.InvalidResult
            ? [meet, .. reported]
            : [.. reported, meet];

    // The thickening as OCCT builds it, checked. One that isn't valid, or reaches too far, where a face comes to a cone's apex
    // is built again with each such cone split in two along a meridian, where splitAtApexes, as OCCT can't close a whole turn
    // of a cone at its own tip with mitred joins but builds each half (decision 6801). Internal for the tests, which turn the
    // split off to reach offset.cone-apex
    internal static Result<Built<Solid>> Thickened(Shape s, double thickness, OffsetOptions options, IProgress<double>? progress,
                                                 CancellationToken cancellationToken, bool splitAtApexes)
    {
        Result<Built<Solid>> made = EngineOperation.Run<Solid>(range =>
        {
            var offset = new MakeOffset();
            // The skin, the only mode OCCT builds, and no removal of self-intersections, which it never does; OffsetShape and Thick pass the same
            offset.Initialize(s, thickness, options.Tolerance, OffsetMode.Skin, options.Intersection, selfInter: false,
                              options.Join, thickening: true, options.RemoveInternalEdges);
            offset.MakeOffsetShape(range);
            if (!offset.IsDone)
            {
                return new EngineOutcome(false, static () => default, Failure: StatusDiagnostics.ToDiagnostic(offset.Error()));
            }
            return new EngineOutcome(true, offset.Shape, MakerOutcome.HistoryOf(new OffsetHistory(offset), [s]));
        }, Failure, progress, cancellationToken, options.CheckResult ? "The thickened solid" : null);
        // A shell of several faces can lose one that closes up, but not keep it; nothing may reach further than the thickness
        // can, given the joins and the shape's angles (decision 6801); and no face may be left out short of the thickness
        if (!options.CheckResult)
        {
            return made;
        }
        bool atApex = OffsetLimits.Apexes(s).Any();
        if (!made.TryGetValue(out Built<Solid>? built))
        {
            // A cone whose seam isn't where its parameters start came out not valid ("Unorientable") rather than too far-reaching
            return splitAtApexes && atApex && made.TryGetInvalid(out _) && SplitAtApexes(s, thickness, options, cancellationToken) is { } rebuilt
                ? rebuilt
                : made;
        }
        const string what = "The thickened solid";
        if (s.AllFaces().Length > 1 && OffsetLimits.Remains(s, thickness, built.Shape, Images(built.History), what) is { } remains)
        {
            return Result<Built<Solid>>.Invalid(built, remains, made.Diagnostics);
        }
        double reach = OffsetLimits.ThickeningReach(s, thickness, options.Join);
        if (OffsetVolumes.ThickeningReaches(s, reach, built.Shape, what) is { } tooFar)
        {
            if (atApex && splitAtApexes && SplitAtApexes(s, thickness, options, cancellationToken) is { } split)
            {
                return split;
            }
            // Said at a cone's apex only where the result ran on along a cone's axis; otherwise as any result too far-reaching
            return OffsetLimits.ApexPassed(s, built.Shape, reach) is { } apex
                ? ConeApexFailure(built, apex.Face, apex.Point, thickness, made.Diagnostics)
                : Result<Built<Solid>>.Invalid(built, tooFar, made.Diagnostics);
        }
        Diagnostic? reachCheck = OffsetReach.Check(s, thickness, options.Join, built.Shape, [], OffsetReach.Kind.Thickening, what, cancellationToken);
        return reachCheck switch
        {
            null => made,
            { IsError: true } => Result<Built<Solid>>.Invalid(built, reachCheck, made.Diagnostics),
            // Not checked, and said so
            _ => Result<Built<Solid>>.Success(built, [.. made.Diagnostics, reachCheck]),
        };
    }

    // The thickening of s with every face that comes to a cone's apex split in two by the plane through the cone's axis that
    // misses its seam, the halves thickened as a shell and their history carried back to the faces split; null where the split
    // or that thickening fails, or what it makes fails a check
    internal static Result<Built<Solid>>? SplitAtApexes(Shape s, double thickness, OffsetOptions options, CancellationToken cancellationToken)
    {
        BoundingBox box = s.BoundingBox();
        double size = 2 * box.Min.DistanceTo(box.Max) + 1;
        var tools = new List<Shape>();
        foreach (var (face, cone) in OffsetLimits.Apexes(s))
        {
            // The plane holding the axis and the meridians a quarter turn either side of where the face's parameters start, its
            // seam for a whole turn: its normal is the cone's direction at that start
            global::Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out _, out _, out _);
            Vector3D seam = new Vector3D(cone.Position.XDirection) * Math.Cos(u0) + new Vector3D(cone.Position.YDirection) * Math.Sin(u0);
            var plane = new PlaneSurface(cone.Apex, new Direction3D(seam));
            if (!Face.FromSurface(plane, (new Interval(-size, size), new Interval(-size, size))).TryGetValue(out Face cut))
            {
                return null;
            }
            tools.Add(cut);
        }
        if (tools.Count == 0
            || !Kerf.Booleans.BooleanOperations.Split([s], tools, cancellationToken: cancellationToken).TryGetValue(out Built<Shape>? pieces))
        {
            return null;
        }
        var halves = pieces.Shape.AllFaces();
        if (halves.Length <= s.AllFaces().Length)
        {
            return null;
        }
        Result<Built<Solid>> thick = Thickened(Shell.Create(halves), thickness, options, null, cancellationToken, splitAtApexes: false);
        if (!thick.TryGetValue(out Built<Solid>? built))
        {
            return null;
        }
        return Result<Built<Solid>>.Success(new Built<Solid>(built.Shape, pieces.History.Then(built.History)), thick.Diagnostics);
    }

    // The only way offset.cone-apex is made: always with what was made, which is wrong
    private static Result<Built<Solid>> ConeApexFailure(Built<Solid> built, Face face, Point3D apex, double thickness,
                                                        ImmutableArray<Diagnostic> diagnostics)
    {
        string where = $"({OffsetLimits.Number(apex.X)}, {OffsetLimits.Number(apex.Y)}, {OffsetLimits.Number(apex.Z)})";
        var error = Diagnostic.Error(ConeApex,
                                     $"The thickened solid is wrong: a conical face comes to a point at {where}, its apex, and the offset "
                                     + "couldn't be built across it, whole or split in two halves along the cone; it came out reaching "
                                     + $"further from the face than a thickening of {OffsetLimits.Number(Math.Abs(thickness))} can. A thick "
                                     + "cone can be made as one cone less another.")
                              .WithShapes([face]);
        return Result<Built<Solid>>.Invalid(built, error, diagnostics);
    }

    // What became of a shape in an offset
    private static Func<Shape, IEnumerable<Shape>> Images(ShapeHistory history) => s => history.Generated(s).Concat(history.Modified(s));

    private static Result<Built<Shape>> OffsetShape(Shape s, double distance, OffsetOptions options, IProgress<double>? progress,
                                                    CancellationToken cancellationToken) =>
        EngineOperation.Run<Shape>(range =>
        {
            var offset = new MakeOffsetShape();
            offset.PerformByJoin(s, distance, options.Tolerance, OffsetMode.Skin, options.Intersection, selfInter: false,
                                 options.Join, options.RemoveInternalEdges, range);
            return Made(offset, s, () => StatusDiagnostics.ToDiagnostic(offset.MakeOffset().Error()));
        }, Failure, progress, cancellationToken, options.CheckResult ? "The offset's result" : null);

    // OCCT's thick solid, of the type asked for: a hollow solid is a solid, a thick solid whatever OCCT makes
    private static Result<Built<T>> Thick<T>(Shape s, NCollection_List<Shape> faces, double thickness, OffsetOptions options, string what,
                                             IProgress<double>? progress, CancellationToken cancellationToken)
        where T : struct, IShape<T> =>
        EngineOperation.Run<T>(range =>
        {
            var thick = new MakeThickSolid();
            thick.MakeThickSolidByJoin(s, faces, thickness, options.Tolerance, OffsetMode.Skin, options.Intersection,
                                       selfInter: false, options.Join, options.RemoveInternalEdges, range);
            return Made(thick, s, () => StatusDiagnostics.ToDiagnostic(thick.MakeOffset().Error()));
        }, Failure, progress, cancellationToken, options.CheckResult ? what : null);

    // What an offset or thick solid left. OCCT's join can be done and leave no shape (a prism whose one side face meets itself at
    // a corner, decision 2634): that fails, saying so, where it was a success holding a null shape
    private static EngineOutcome Made(MakeShape maker, Shape s, Func<Diagnostic?> status) =>
        maker.IsDone && maker.Shape().IsNull
            ? new EngineOutcome(false, static () => default, Failure: status() ?? NoShape)
            : MakerOutcome.Done(maker, [s], status);

    private static readonly Diagnostic NoShape = Diagnostic.Error(Failed, "The offset couldn't be built: it made no shape.");

    // Round joins at an apex can fail, or give nonsense, where mitres give the right solid (decision 1938): the options to try again
    // with, or null. Moved inwards, past a convex edge, the two joins make the same solid.
    private static OffsetOptions? MitredInstead(Shape s, OffsetOptions options, CancellationToken cancellationToken) =>
        options.Join == JoinKind.Arc && !cancellationToken.IsCancellationRequested && HasApex(s)
            ? options with { Join = JoinKind.Intersection }
            : null;

    // A face placed by a reflection (a placement that mirrors, which Moved and Located allow unless told to throw): OCCT's
    // offset reads such a face's normals against its material the wrong way round and mixes placed with unplaced geometry, and
    // gave valid solids inside out or of the wrong size, so it is refused before anything is made (decision 6803)
    private static Diagnostic? Reflected(Shape s)
    {
        foreach (Face face in s.AllFaces())
        {
            global::Kerf.Engine.Topology.Brep.Tool.Surface(face, out Placement placement);
            if (placement.Transformation.IsNegative)
            {
                return Diagnostic.Error(DiagnosticCode.InvalidInput,
                                        "A face is placed by a reflection, which an offset can't move: mirror the shape with Mirrored, "
                                        + "which mirrors its geometry, rather than by its placement.").WithShapes([face]);
            }
        }
        return null;
    }

    // A conical face closed at its apex by a degenerate edge
    private static bool HasApex(Shape s) =>
        s.AllFaces().Any(f => f.TryGetSurface(out Surface? surface) && surface is ConicalSurface
                              && f.AllEdges().Any(e => e.IsDegenerated));

    private static Diagnostic JoinWarning(Diagnostic wrong) =>
        Diagnostic.Warning(JoinChanged, "Made with mitred joins, not the round ones asked for, which failed: "
                                        + char.ToLowerInvariant(wrong.Message[0]) + wrong.Message[1..]);

    // The faces to leave open, which must be the shape's
    private static NCollection_List<Shape> Openings(Shape shape, IEnumerable<Face> openings)
    {
        var faces = new NCollection_List<Shape>();
        var own = shape.AllFaces();
        foreach (Face face in openings)
        {
            MakerOutcome.NotNull(face, nameof(openings));
            if (!own.Any(f => f.IsSame(face)))
            {
                throw new KernelArgumentException("An opening isn't one of the shape's faces.", nameof(openings));
            }
            faces.Append(face);
        }
        return faces;
    }

    private static void NonZero(double value, string name)
    {
        if (!(Math.Abs(value) > Tolerances.Confusion) || double.IsInfinity(value))
        {
            throw new KernelArgumentOutOfRangeException(name, value, "The distance must be a non-zero number.");
        }
    }

    // BRepOffset_MakeOffset's history methods, for a History of its inputs
    private sealed class OffsetHistory(MakeOffset offset) : History.IAlgorithm
    {
        public bool IsDeleted(in Shape s) => offset.IsDeleted(s);

        public IEnumerable<Shape> Modified(in Shape s) => offset.Modified(s);

        public IEnumerable<Shape> Generated(in Shape s) => offset.Generated(s);
    }
}
