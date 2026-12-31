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
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: arc joins, only adjacent faces intersected.</summary>
    public static OffsetOptions Default { get; } = new();

    /// <summary>The coincidence tolerance.</summary>
    public double Tolerance { get; init; } = 1e-4;

    // No mode and no removal of self-intersections: OCCT's offset takes both and uses neither (it builds only the skin, a
    // side of the shape, and removes nothing), so an option for either could only give something other than what was asked

    /// <summary>How the gaps between the offset faces are filled: arcs (pipes and spheres), or by extending and
    /// intersecting them. <see cref="JoinKind.Tangent"/> is refused (<see cref="OffsetDiagnostics.JoinRefused"/>), and a value
    /// that isn't one of <see cref="JoinKind"/>'s throws <see cref="ArgumentOutOfRangeException"/>.</summary>
    public JoinKind Join { get; init; } = JoinKind.Arc;

    /// <summary>Intersect every pair of offset faces, not only adjacent ones.</summary>
    public bool IntersectAllFaces { get; init; }

    /// <summary>Remove internal edges from the result.</summary>
    public bool RemoveInternalEdges { get; init; }
}

/// <summary>How a planar wire or face is offset in its plane (OCCT's <c>BRepOffsetAPI_MakeOffset</c>).</summary>
public sealed record Offset2DOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: arc joins, closed result.</summary>
    public static Offset2DOptions Default { get; } = new();

    /// <summary>How the corners are joined: arcs, or by extending and intersecting the edges. <see cref="JoinKind.Tangent"/>
    /// is refused (<see cref="OffsetDiagnostics.JoinRefused"/>), and a value that isn't one of <see cref="JoinKind"/>'s throws
    /// <see cref="ArgumentOutOfRangeException"/>.</summary>
    public JoinKind Join { get; init; } = JoinKind.Arc;

    /// <summary>For an open wire: offset it on one side only, open, rather than around it.</summary>
    public bool OneSided { get; init; }
}

/// <summary>
/// Offsets (docs/api/offsets-features.md; OCCT's <c>BRepOffset</c> and <c>BRepOffsetAPI</c>), as static methods and
/// extension members: <c>OffsetOperations.Hollow(box, [top], -2)</c> or <c>box.Hollow([top], -2)</c>. A failure is the
/// engine's <c>BRepOffset_Error</c> as a diagnostic (<c>offset.c0-geometry</c>…).
/// </summary>
public static partial class OffsetOperations
{
    private static readonly Diagnostic Failure = Diagnostic.Error(OffsetDiagnostics.Failed, "The offset couldn't be built.");

    /// <summary>
    /// The failure for the tangent join, which no offset builds, or null for <see cref="JoinKind.Arc"/> and
    /// <see cref="JoinKind.Intersection"/>.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="join"/> isn't a value of <see cref="JoinKind"/>: misuse,
    /// not a choice a caller could have made.</exception>
    internal static Diagnostic? Refused(JoinKind join, string paramName = "options") => join switch
    {
        JoinKind.Arc or JoinKind.Intersection => null,
        JoinKind.Tangent => Diagnostic.Error(OffsetDiagnostics.JoinRefused,
            "The tangent join isn't one an offset builds: OCCT names it but never built it. Join with JoinKind.Arc (rounded) or JoinKind.Intersection (sharp)."),
        _ => throw new KernelArgumentOutOfRangeException(paramName, join, "The join must be JoinKind.Arc or JoinKind.Intersection."),
    };

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>Every face of the shape moved by <paramref name="distance"/> along its normal (outwards when
        /// positive), the gaps joined.</summary>
        public Result<ShapeWithHistory<Shape>> Offset(double distance, OffsetOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            options ??= OffsetOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            NonZero(distance, nameof(distance));
            if (Refused(options.Join) is { } refused)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([refused]);
            }
            return Unmirrored(s, (plain, _) => Checked(plain, distance, options, "The offset's result", [], isWall: false, reversed: false,
                                                       (on, _, d, o, p) => OffsetShape(on, d, o, p, cancellationToken), progress, cancellationToken));
        }

        /// <summary>A face or shell made a solid of <paramref name="thickness"/> (along its normal when positive).</summary>
        public Result<ShapeWithHistory<Solid>> Thicken(double thickness, OffsetOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            options ??= OffsetOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            if (s.Type is not (ShapeKind.Face or ShapeKind.Shell))
            {
                throw new KernelArgumentException($"Only a face or a shell can be thickened, not a {s.Type}.", nameof(shape));
            }
            NonZero(thickness, nameof(thickness));
            if (Refused(options.Join) is { } refused)
            {
                return Result<ShapeWithHistory<Solid>>.Failure([refused]);
            }
            return Unmirrored(s, (plain, _) => Thickening(plain, thickness, options, progress, cancellationToken));
        }

        /// <summary>
        /// The shape made a thick solid: its faces offset by <paramref name="thickness"/> with <paramref name="openings"/>
        /// (its own faces) left open (OCCT's <c>BRepOffsetAPI_MakeThickSolid</c>): <c>Hollow</c> for any shape, the result
        /// whatever OCCT makes. With no openings it's the offset, turned inside out when <paramref name="thickness"/> is positive,
        /// as OCCT has it. Of a solid it's checked and retried as <c>Offset</c> and <c>Hollow</c> are (decisions 1918 and 1938).
        /// <para>How it differs from <c>Hollow</c>, which takes only a solid: given a solid and no openings, this makes the
        /// offset turned inside out (OCCT's thick solid), where <c>Hollow</c> makes a wall of the given thickness; with
        /// openings both make the wall, and this returns it as a <see cref="Shape"/>, which may be several solids, with the warning
        /// <see cref="OffsetDiagnostics.NotConnectedShell"/> (decision 89307).</para>
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null, or an opening isn't one of its faces.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="thickness"/> is zero.</exception>
        public Result<ShapeWithHistory<Shape>> ThickSolid(IEnumerable<Face> openings, double thickness, OffsetOptions? options = null,
                                               IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(openings);
            options ??= OffsetOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            NonZero(thickness, nameof(thickness));
            if (Refused(options.Join) is { } refused)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([refused]);
            }
            NCollection_List<Shape> given = Openings(s, openings);
            return Unmirrored(s, (plain, own) =>
            {
                var faces = new NCollection_List<Shape>();
                foreach (Shape face in given)
                {
                    faces.Append(own(face));
                }
                // With no openings it's the offset, turned inside out when outwards (OCCT's MakeThickSolid); with them, a wall
                return Checked(plain, thickness, options, "The thick solid", [.. faces.Select(static f => (Face)f)], isWall: !faces.IsEmpty(), reversed: faces.IsEmpty() && thickness > 0,
                               (on, open, d, o, p) => Thick<Shape>(on, Listed(open), d, o, "The thick solid", on.IsSame(plain), p, cancellationToken), progress, cancellationToken);
            });
        }

        /// <summary>A planar wire or face offset by <paramref name="distance"/> in its plane (outwards when positive).</summary>
        public Result<ShapeWithHistory<Shape>> Offset2D(double distance, Offset2DOptions? options = null)
        {
            options ??= Offset2DOptions.Default;
            Shape s = shape.AsShape();
            MakerOutcome.NotNull(s, nameof(shape));
            if (s.Type is not (ShapeKind.Wire or ShapeKind.Face))
            {
                throw new KernelArgumentException($"Only a wire or a face can be offset in its plane, not a {s.Type}.", nameof(shape));
            }
            if (Refused(options.Join) is { } refused)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([refused]);
            }
            return EngineOperation.Run<Shape>(range =>
            {
                MakeWireOffset offset = s.Type == ShapeKind.Face
                    ? new MakeWireOffset((Face)s, options.Join, options.OneSided)
                    : new MakeWireOffset((Wire)s, options.Join, options.OneSided);
                offset.Perform(distance);
                return StoodIn(MakerOutcome.Done(offset, [s], () => Refused(offset) ?? Diagnostic.Error(OffsetDiagnostics.NotPlanar,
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
        public Result<ShapeWithHistory<Shape>> Offset2D(double distance, Face plane, Offset2DOptions? options = null)
        {
            options ??= Offset2DOptions.Default;
            Wire w = wire;
            MakerOutcome.NotNull(w, nameof(wire));
            MakerOutcome.NotNull(plane, nameof(plane));
            if (Refused(options.Join) is { } refused)
            {
                return Result<ShapeWithHistory<Shape>>.Failure([refused]);
            }
            return EngineOperation.Run<Shape>(range =>
            {
                var offset = new MakeWireOffset();
                offset.Init(plane, options.Join, options.OneSided);
                offset.AddWire(w);
                offset.Perform(distance);
                return StoodIn(MakerOutcome.Done(offset, [w], () => Refused(offset) ?? Diagnostic.Error(OffsetDiagnostics.NotPlanar,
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
        Diagnostic warning = Diagnostic.Warning(OffsetDiagnostics.Approximated, message)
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
        public Result<ShapeWithHistory<Solid>> Hollow(IEnumerable<Face> openings, double thickness, OffsetOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            KernelArgumentNullException.ThrowIfNull(openings);
            options ??= OffsetOptions.Default;
            Solid s = solid;
            MakerOutcome.NotNull(s, nameof(solid));
            NonZero(thickness, nameof(thickness));
            if (Refused(options.Join) is { } refused)
            {
                return Result<ShapeWithHistory<Solid>>.Failure([refused]);
            }
            var given = new NCollection_List<Shape>();
            foreach (Face face in openings)
            {
                MakerOutcome.NotNull(face, nameof(openings));
                if (!s.AllFaces().Any(f => f.IsSame(face)))
                {
                    throw new KernelArgumentException("An opening isn't one of the solid's faces.", nameof(openings));
                }
                given.Append(face);
            }
            return Unmirrored(s, (plain, own) =>
            {
                var faces = new NCollection_List<Shape>();
                foreach (Shape face in given)
                {
                    faces.Append(own(face));
                }
                return Checked(plain, thickness, options, "The hollow solid", [.. faces.Select(static f => (Face)f)], isWall: true, reversed: false,
                               (on, open, d, o, p) => Thick<Solid>(on, Listed(open), d, o, "The hollow solid", on.IsSame(plain), p, cancellationToken), progress, cancellationToken);
            });
        }
    }

    // Decision 1918's check of size and decision 1938's retry with mitres, for every offset of a solid: what build makes with the
    // options, checked unless they say not to, and made again with mitred joins if round ones failed at an apex. The retry counts
    // only if it passes every check the first had; otherwise the first failure stands, holding its shape. Reversed: the result
    // is the offset turned inside out, so it's checked the right way out.
    private static Result<ShapeWithHistory<T>> Checked<T>(Shape input, double distance, OffsetOptions options, string what, Face[] openings, bool isWall, bool reversed,
                                               Rebuild<T> build, IProgress<double>? progress, CancellationToken cancellationToken)
        where T : struct, IShape<T>
    {
        Result<ShapeWithHistory<T>> made = CheckedMade(input, distance, options, what, openings, isWall, reversed, build, progress, cancellationToken);
        // Decision 189901: whichever way it was made, and whichever check it passed. A plain failure, as Kerf.Modeling would repair an invalid result, and the
        // repair leaves the gap
        if (options.CheckResult && made.TryGetValue(out ShapeWithHistory<T>? whole) && OffsetSeams.Parted(input, whole.Shape.AsShape(), distance, what, cancellationToken) is { } parted)
        {
            return Result<ShapeWithHistory<T>>.Failure([parted, .. made.Diagnostics]);
        }
        // Decision 89307: a wall of several solids says so every time, whichever way it was made
        if (isWall && openings.Length > 0 && made.TryGetValue(out ShapeWithHistory<T>? walls) && walls.Shape.AsShape().AllSolids().Length is var solids && solids > Math.Max(1, input.AllSolids().Length))
        {
            made = Result<ShapeWithHistory<T>>.Success(walls, [.. made.Diagnostics, Diagnostic.Warning(OffsetDiagnostics.NotConnectedShell,
                $"{what} is {solids} separate solids: with its openings taken away, the faces kept don't hang together.").WithValue("solids", solids)]);
        }
        // A result made only to a tolerance far past the one asked says so, checked or not (decision 3146)
        return made.TryGetValue(out ShapeWithHistory<T>? built) && ToleranceGrown(input, built.Shape.AsShape(), options.Tolerance, what) is { } grown
            ? Result<ShapeWithHistory<T>>.Success(built, [.. made.Diagnostics, grown])
            : made;
    }

    /// <summary>A solid's whole offset, checked, on the way to another operation's result: not made again on a scaled copy where it
    /// fails, as that operation is itself (decision 75003).</summary>
    internal static Result<ShapeWithHistory<Shape>> OffsetOnce(Shape s, double distance, OffsetOptions options, bool scaledToo, CancellationToken cancellationToken) =>
        InexactFits.Watched(() => CheckedMade(s, distance, options with { CheckResult = true }, "The offset's result", [], isWall: false, reversed: false,
                                              (on, _, d, o, p) => OffsetShape(on, d, o, p, cancellationToken), null, cancellationToken, scaledToo: scaledToo));

    // How many times the tolerance asked (or the input's, if larger) a result's tolerance may grow before it is said
    private const double GrownFactor = 100;

    /// <summary>
    /// The warning <c>offset.tolerance-grown</c> where the result's largest tolerance, of its edges (not degenerate) and vertices,
    /// is more than 100 times the larger of the tolerance asked and the input's (decision 3146), or null. One pass over the
    /// result's edges and vertices and the input's.
    /// </summary>
    internal static Diagnostic? ToleranceGrown(Shape input, Shape result, double asked, string what)
    {
        double inputs = Math.Max(Math.Max(asked, Largest(input)), Precision.Confusion());
        double largest = Largest(result);
        if (!(largest > GrownFactor * inputs))
        {
            return null;
        }
        return Diagnostic.Warning(OffsetDiagnostics.ToleranceGrown, FormattableString.Invariant(
                $"{what} is made only to a tolerance of {largest:G3}, more than {GrownFactor:G} times the {inputs:G3} asked: its faces meet only to within that, and a Boolean or a measure of it is sure only to that."))
            .WithValue("largest", largest).WithValue("asked", inputs);

        static double Largest(Shape shape)
        {
            double most = 0;
            for (var edges = new Explorer(shape, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge edge = (Edge)edges.Current();
                if (!Engine.Topology.Brep.Tool.Degenerated(edge))
                {
                    most = Math.Max(most, Engine.Topology.Brep.Tool.Tolerance(edge));
                }
            }
            for (var vertices = new Explorer(shape, ShapeKind.Vertex); vertices.More(); vertices.Next())
            {
                most = Math.Max(most, Engine.Topology.Brep.Tool.Tolerance((Vertex)vertices.Current()));
            }
            return most;
        }
    }

    private static Result<ShapeWithHistory<T>> CheckedMade<T>(Shape input, double distance, OffsetOptions options, string what, Face[] openings, bool isWall, bool reversed,
                                               Rebuild<T> rebuild, IProgress<double>? progress, CancellationToken cancellationToken, bool scaledToo = true)
        where T : struct, IShape<T>
    {
        Result<ShapeWithHistory<T>> Build(OffsetOptions o, IProgress<double>? p) => rebuild(input, openings, distance, o, p);
        var folds = new OffsetFolds.Known(input, distance, openings, Cancellation.Effective(cancellationToken));
        Result<ShapeWithHistory<T>> made = Build(options, progress);
        Diagnostic? wrong = null, unverified = null;
        bool meetFound = false;
        // Why the wall made by slabs is refused, where what was wrong is how it fell into several solids
        Diagnostic? parted = null;
        // And why it is refused otherwise, said after the engine's own reasons
        Diagnostic? unlaid = null;
        // The first wall refused for a strip left beneath an opening (decision 89308), which is said before every other reason: another wall is what it needs
        Diagnostic? strip = null;
        Diagnostic? meetCache = null;
        if (!options.CheckResult)
        {
            // Decision 3631: unchecked, a part small enough to be retried scaled is still checked valid, so an engine's
            // invalid solid there is made again on a scaled copy; at any other size the result is OCCT's, as asked
            return Scaled.Exponent(input) is not { } exponent ? made
                : made.TryGetValue(out ShapeWithHistory<T>? raw) && Validity.Problem(raw.Shape.AsShape(), what) is null ? made
                : !made.IsSuccess && !Scaled.Retryable(made.Error) ? made
                : UncheckedRetry(exponent);
        }
        // Decision 2900: the checks after the build (the crossing check's walks above all) hear the operation's Cancel too
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        bool folded = false;
        if (made.TryGetValue(out ShapeWithHistory<T>? built))
        {
            // Decision 87502: a fold is cut away along its crease first, and what that leaves passes every check a first result
            // does; where it can't be, the folded result is judged below. A face past its centre and still there is no fold to cut
            if (folds.Folded.Count > 0 && OffsetLimits.Remains(input, distance, built.Shape.AsShape(), Images(built.History), what) is null
                && Creased(built, options, out folded) is { } creased)
            {
                return Result<ShapeWithHistory<T>>.Success(creased.Made, [.. made.Diagnostics, .. Warned(creased.Unverified, folds, what)]);
            }
            if ((wrong = Told(Wrong(built, options.Join, out unverified, foldless: !folded))) is null)
            {
                return Warned(unverified, folds, what) is { IsEmpty: false } warned ? Result<ShapeWithHistory<T>>.Success(built, [.. made.Diagnostics, .. warned]) : made;
            }
        }
        // Where a face was left out besides a fold, that says more of why: nothing may be left at this distance at all
        if (wrong is { } fold && OffsetFolds.Said(fold) && Reach(built!, options.Join) is { IsError: true } left)
        {
            wrong = left;
        }
        if (MitredInstead(input, options, cancellationToken) is { } mitred
            && Build(mitred, null) is var retried
            && retried.TryGetValue(out ShapeWithHistory<T>? other)
            && Wrong(other, mitred.Join, out Diagnostic? otherUnverified) is null)
        {
            return Result<ShapeWithHistory<T>>.Success(other, [.. retried.Diagnostics, JoinWarning(wrong ?? made.Error!), .. Warned(otherUnverified, folds, what)]);
        }
        // Decision 87904: the same solid by round joins, so nothing is said of the join
        if (RoundInstead(input, openings, distance, options, cancellationToken) is { } round
            && Build(round, null) is var rounded
            && rounded.TryGetValue(out ShapeWithHistory<T>? same)
            && Wrong(same, round.Join, out Diagnostic? sameUnverified) is null)
        {
            return Result<ShapeWithHistory<T>>.Success(same, [.. rounded.Diagnostics, .. Warned(sameUnverified, folds, what)]);
        }
        // Decision 89302: opened at flat faces, the wall has another way to be made, tried where the engine's own came to nothing or came
        // out wrong; for a part small enough to be made scaled up, only where that fails too
        bool small = scaledToo && Scaled.Exponent(input) is not null;
        if (!small && Laid() is { } opened)
        {
            return opened;
        }
        // Decision 3631: a small part that failed for a reason of accuracy is made again on a copy scaled up by a power of two,
        // its result scaled back and checked here, at the caller's size, as the first was; where that fails too, the first
        // failure stands, with a note that the retry was made. Not where faces facing each other meet: that is the failure's
        // reason at any scale
        // Decision 3554: at every size, a large part scaled down as a small one is scaled up
        if (scaledToo && Scaled.Exponent(input, anySize: true) is { } k && Scaled.Retryable(wrong ?? made.Error) && Meet() is null)
        {
            Result<ShapeWithHistory<T>> again = ScaledRetry(k, FirstFailure);
            return again.IsSuccess ? again : small && Laid() is { } laid ? laid : Parted(again);
        }
        return small && Laid() is { } last ? last : Parted(FirstFailure());

        Result<ShapeWithHistory<T>> Parted(Result<ShapeWithHistory<T>> refused) => refused.IsSuccess ? refused
            : StripFirst((parted ?? unlaid) is null ? refused
                : parted is not null ? Result<ShapeWithHistory<T>>.Failure([parted, .. refused.Diagnostics.Where(static d => d.Code != OffsetDiagnostics.NotConnectedShell)])
                : refused.TryGetInvalid(out ShapeWithHistory<T>? invalid) ? Result<ShapeWithHistory<T>>.Invalid(invalid, [.. refused.Diagnostics, unlaid!])
                : Result<ShapeWithHistory<T>>.Failure([.. refused.Diagnostics, unlaid!]));

        // A refusal with the strip said first, where a wall had one, or would have had one where none came so far. Only the words change: callers go by the
        // first error's code and values, and by whether what was made is carried, so all stay
        Result<ShapeWithHistory<T>> StripFirst(Result<ShapeWithHistory<T>> refused)
        {
            strip ??= isWall && distance < 0 && options.Join == JoinKind.Arc ? OffsetDepths.Strip(input, openings, -distance, options.Join, null, what) : null;
            if (strip is null)
            {
                return refused;
            }
            ImmutableArray<Diagnostic> all = [refused.Error! with { Message = strip.Message }, .. refused.Diagnostics.Where(d => d.Message != strip.Message)];
            return refused.TryGetInvalid(out ShapeWithHistory<T>? invalid) ? Result<ShapeWithHistory<T>>.Invalid(invalid, all) : Result<ShapeWithHistory<T>>.Failure(all);
        }

        Diagnostic? Told(Diagnostic? found)
        {
            strip ??= found is not null && OffsetDepths.IsStrip(found) ? found : null;
            return found;
        }

        Result<ShapeWithHistory<T>>? Laid()
        {
            if (!isWall || distance >= 0 || openings.Length == 0)
            {
                return default;
            }
            var dropped = new List<Face>();
            Result<ShapeWithHistory<T>> laid = EngineOperation.Run<T>(_ => OffsetSlabs.Open(input, openings, distance, options, dropped, cancellationToken) is not { } open
                                                                           ? new EngineOutcome(false, static () => default, Failure: NoShape) : Alone(open), Failure, null, cancellationToken, what);
            if (!laid.TryGetValue(out ShapeWithHistory<T>? wall))
            {
                parted = laid.Diagnostics.FirstOrDefault(static d => d.Code == OffsetDiagnostics.NotConnectedShell || d.Message == OffsetSlabs.KnifeEdge.Message);
                return default;
            }
            // The kept faces' own offsets say where to look for a room here, where nothing was thrown away in making it
            Diagnostic? unmade = Told(Wrong(wall, options.Join, out Diagnostic? wallUnverified));
            parted = unmade?.Code == OffsetDiagnostics.NotConnectedShell ? unmade : null;
            // Nothing else vouches for a wall made so: where this can't be told, it isn't given
            unmade ??= Lost(input, openings, distance, options.Join, dropped, wall.Shape.AsShape(), isWall: true, what, cancellationToken, remade: true);
            unlaid = unmade is null ? null : unmade with { Severity = Severity.Error, Message = "Made another way, as the solid less its room, it was refused too: " + unmade.Message };
            return unmade is null
                ? Result<ShapeWithHistory<T>>.Success(wall, [.. laid.Diagnostics, .. Warned(wallUnverified, folds, what)])
                : default(Result<ShapeWithHistory<T>>?);
        }

        // Where one solid is what is given, a wall of several can't be (decision 89307)
        EngineOutcome Alone(EngineOutcome open) =>
            typeof(T) == typeof(Solid) && open.IsDone && open.Shape().AllSolids().Length is > 1 and var solids
                ? new EngineOutcome(false, static () => default, Failure: Diagnostic.Error(OffsetDiagnostics.NotConnectedShell,
                    $"{what} would be {solids} separate solids, and Hollow gives one: ThickSolid gives them all.").WithValue("solids", solids))
                : open;

        // Decision 3631: the retry on a copy scaled by 2^k, its result taken only where it passes every check a first run's
        // does, here, at the caller's size (the validity check, then Wrong: the volumes, a face left out, the reach, faces
        // that cross), checked or not, as it stands in for what the engine made; otherwise the first failure, the note that
        // the retry failed too and, where the retry made something Wrong refused, why
        Result<ShapeWithHistory<T>> ScaledRetry(int exponent, Func<Result<ShapeWithHistory<T>>> first)
        {
            Diagnostic? refusedScaled = null;
            if (Scaled.Attempt(input, openings, distance, options, exponent, what, rebuild, cancellationToken) is { } scaled)
            {
                if ((refusedScaled = Told(Wrong(scaled.Made, options.Join, out Diagnostic? scaledUnverified))) is null)
                {
                    return scaled.Taken(Warned(scaledUnverified, folds, what));
                }
            }
            Result<ShapeWithHistory<T>> standing = first();
            return Scaled.Noted(standing, Scaled.FailedToo(exponent, what, invalidKept: standing.IsSuccess), refusedScaled);
        }

        // Unchecked (decision 3631): the retry hears the operation's Cancel in its checks too; faces that meet aren't retried
        Result<ShapeWithHistory<T>> UncheckedRetry(int exponent)
        {
            cancellationToken = Cancellation.Effective(cancellationToken);
            using Cancellation.Scope scope = Cancellation.Enter(cancellationToken);
            Cancellation.ThrowIfRequested(cancellationToken);
            return Meet() is null ? ScaledRetry(exponent, () => made) : made;
        }

        Result<ShapeWithHistory<T>> FirstFailure()
        {
            // Opposite faces moved inwards until they meet say why, where the measure that found it wrong (or nothing made) doesn't
            // (Swarf's request 14); a face moved past its centre keeps its own account
            {
                if (Meet() is { } meet)
                {
                    if (wrong is not null)
                    {
                        return Result<ShapeWithHistory<T>>.Invalid(built!, [meet, wrong, .. made.Diagnostics]);
                    }
                    // A result the validity check refused still carries what was made
                    return made.TryGetInvalid(out ShapeWithHistory<T>? invalid)
                        ? Result<ShapeWithHistory<T>>.Invalid(invalid, FacesMeetPlaced(meet, made.Diagnostics))
                        : Result<ShapeWithHistory<T>>.Failure(FacesMeetPlaced(meet, made.Diagnostics));
                }
            }
            if (wrong is not null)
            {
                return Result<ShapeWithHistory<T>>.Invalid(built!, wrong, made.Diagnostics);
            }
            // Nothing made, or nothing valid: a bend tighter than the distance is said, after the engine's own account (decision 87501)
            return made.IsSuccess || OffsetFolds.Note(folds, what) is not { } note ? made
                : made.TryGetInvalid(out ShapeWithHistory<T>? notValid) ? Result<ShapeWithHistory<T>>.Invalid(notValid, [.. made.Diagnostics, note])
                : Result<ShapeWithHistory<T>>.Failure([.. made.Diagnostics, note]);
        }

        // Faces moved inwards that meet those facing them, where the first failure says no more (nothing made, not valid, a face
        // left out), worked out once
        Diagnostic? Meet()
        {
            if (!meetFound)
            {
                meetFound = true;
                meetCache = wrong is not { } known || known.Code == DiagnosticCode.InvalidResult || known.Code == OffsetDiagnostics.FaceLeftOut
                    ? OffsetLimits.FacesMeet(input, openings, distance, what, isWall, cancellationToken)
                    : null;
            }
            return meetCache;
        }

        // The result with every fold in it cut away, checked as any is; null where one can't be, or there is none
        (ShapeWithHistory<T> Made, Diagnostic? Unverified)? Creased(ShapeWithHistory<T> result, OffsetOptions with, out bool folded)
        {
            folded = false;
            ShapeWithHistory<T> at = result;
            // One fold at a time, each cut taking one away, until none is left
            for (int k = 0; ; k++)
            {
                if (OffsetFolds.Find(folds, with.Tolerance, at.Shape.AsShape(), Images(at.History)) is not { } fold)
                {
                    break;
                }
                folded = true;
                Cancellation.ThrowIfRequested(cancellationToken);
                if (k == MostFolds || OffsetCreases.Trim(at.Shape.AsShape(), fold, folds, Math.Clamp(with.Tolerance / 10, Tolerances.Linear, 1e-5)) is not { } trimmed
                    || !trimmed.Shape.TryAs(out T shape))
                {
                    return null;
                }
                at = new ShapeWithHistory<T>(shape, at.History.Then(trimmed.History));
            }
            return folded && Validity.Problem(at.Shape.AsShape(), what) is null && Wrong(at, with.Join, out Diagnostic? notChecked, foldless: true) is null ? (at, notChecked) : null;
        }

        Diagnostic? Reach(ShapeWithHistory<T> result, JoinKind join) =>
            OffsetReach.Check(input, distance, join, reversed ? result.Shape.AsShape().Reversed() : result.Shape.AsShape(), openings,
                              isWall ? OffsetReach.Kind.Wall : OffsetReach.Kind.Offset, what, cancellationToken);

        // The error if the result is wrong, or null, with the warning if it couldn't be checked for a face left out. That check
        // is of solids: the offset of a face or shell is a face or shell, with no inside to check
        Diagnostic? Wrong(ShapeWithHistory<T> result, JoinKind join, out Diagnostic? notChecked, bool foldless = false)
        {
            notChecked = null;
            Shape shape = result.Shape.AsShape();
            Shape outward = reversed ? shape.Reversed() : shape;
            // Decision 89307
            if (isWall && OffsetSlabs.Unfounded(input, openings, shape, result.History, distance, what) is { } unfounded)
            {
                return unfounded;
            }
            if ((OffsetVolumes.Check(input, distance, join, outward, what, isWall, openings)
                 ?? OffsetLimits.Remains(input, distance, shape, Images(result.History), what)) is { } wrongBefore)
            {
                return wrongBefore;
            }
            if (input.AllSolids().Length == 0)
            {
                // A face or shell that folds over itself is still said, as a warning: moved past a bend it has no inside to be wrong
                // about (decision 87501)
                notChecked = (foldless ? OffsetFolds.Untold(folds, options.Tolerance, shape, Images(result.History), what) : OffsetFolds.Check(folds, options.Tolerance, shape, Images(result.History), what)) is { } over
                    ? over with { Severity = Severity.Warning }
                    : null;
                return null;
            }
            // Decision 87501: a face moved past the radius of a hollow bend in it, its fold still in the result
            Diagnostic? fold = foldless ? OffsetFolds.Untold(folds, options.Tolerance, shape, Images(result.History), what) : OffsetFolds.Check(folds, options.Tolerance, shape, Images(result.History), what);
            if (fold is { IsError: true })
            {
                return fold;
            }
            if (Crossing(input, distance, join, openings, outward, result.History, what) is { } crossing)
            {
                return crossing;
            }
            // Decision 75004
            if (OffsetOpenings.Covered(outward, input, openings, distance, join, what) is { } covered)
            {
                return covered;
            }
            Diagnostic? reach = Reach(result, join);
            if (reach is not { IsError: true } && isWall && OffsetDepths.Check(input, openings, distance, join, outward, what) is { } depth)
            {
                return depth;
            }
            if (reach is { IsError: false })
            {
                notChecked = reach;
                return null;
            }
            notChecked = reach is null ? fold : null;
            return reach;
        }
    }

    // Folds of one offset cut away, one after another
    private const int MostFolds = 24;

    // What is said of a result taken: what couldn't be checked, and beside it the small pieces the last look for folds, which was at this result, found in it
    private static ImmutableArray<Diagnostic> Warned(Diagnostic? warning, OffsetFolds.Known folds, string what)
    {
        ImmutableArray<Diagnostic> said = warning is null ? [] : [warning];
        return OffsetFolds.Pieces(folds, what) is { } pieces ? said.Add(pieces) : said;
    }

    // An offset's build on a shape (the caller's, or a copy of it scaled, decision 3631): its openings among that shape's faces,
    // the distance, the options and the progress to report
    internal delegate Result<ShapeWithHistory<T>> Rebuild<T>(Shape on, Face[] openings, double distance, OffsetOptions options, IProgress<double>? progress)
        where T : struct, IShape<T>;

    // The openings as the engine's list
    private static NCollection_List<Shape> Listed(Face[] openings)
    {
        var list = new NCollection_List<Shape>();
        foreach (Face face in openings)
        {
            list.Append(face);
        }
        return list;
    }

    /// <summary>
    /// <paramref name="meet"/> among what a build that failed <paramref name="reported"/>: first only ahead of a failure that
    /// says no more than that nothing was made (<see cref="OffsetDiagnostics.Failed"/>: no shape, not done, or an unknown error) or that what was
    /// made isn't valid (<c>kerf.invalid-result</c>, Kerf's own check, as for a result found wrong); any other status the kernel
    /// gave says more, and stays the first error, this after it.
    /// </summary>
    internal static ImmutableArray<Diagnostic> FacesMeetPlaced(Diagnostic meet, ImmutableArray<Diagnostic> reported) =>
        reported.FirstOrDefault(static d => d.IsError) is not { } first || first.Code == OffsetDiagnostics.Failed || first.Code == DiagnosticCode.InvalidResult
            ? [meet, .. reported]
            : [.. reported, meet];

    // A face or shell thickened, as Thicken: one face is refused at or past a centre it curves about, before OCCT turns its
    // offset inside out (decision 2578); but a cone's side that comes to its apex, thickened towards its axis, is built in two
    // halves as it is outwards, checked as any thickening is, and refused only where that fails or comes out wrong (decision 2818)
    private static Result<ShapeWithHistory<Solid>> Thickening(Shape s, double thickness, OffsetOptions options, IProgress<double>? progress,
                                                   CancellationToken cancellationToken)
    {
        // Decision 2900: the thickening's own checks after its build (Remains, the reach, Crossing's walks) hear its Cancel
        // too (review 2's SHOULD 4)
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        var faces = s.AllFaces();
        if (options.CheckResult && faces.Length == 1 && OffsetLimits.Thickening(faces[0], thickness) is { } tooLarge)
        {
            if (!OffsetLimits.PointedTowardsItsAxis(faces[0], thickness))
            {
                return Result<ShapeWithHistory<Solid>>.Failure([tooLarge]);
            }
            if (OffsetLimits.PointedPastItsWideEnd(faces[0], thickness) is { } pastWideEnd)
            {
                return Result<ShapeWithHistory<Solid>>.Failure([pastWideEnd]);
            }
            // Built in halves, as a whole turn is what OCCT can't close at the tip; part of a turn is split through its middle
            if (SplitAtApexes(s, thickness, options, cancellationToken) is { } split)
            {
                return split;
            }
            // At the wide end's limit itself the rim's offset closes to a point on the axis, which the halves can't make (review
            // 2: 11.1803398875 failed where a billionth either side built); a tenth of the face's tolerance under it they do, the
            // same solid to within that tolerance, which is what a thickness within it of the limit asks (decision 2818)
            if (OffsetLimits.PointedAtItsWideEnd(faces[0], thickness) is { } underIt
                && SplitAtApexes(s, underIt, options, cancellationToken) is { } atLimit)
            {
                return atLimit;
            }
            return Result<ShapeWithHistory<Solid>>.Failure([OffsetLimits.PointedRefused(faces[0])]);
        }
        Result<ShapeWithHistory<Solid>> made = Thickened(s, thickness, options, progress, cancellationToken, splitAtApexes: true);
        // A round join can turn a sheet's end back over a wall beside it (decision 88806). Not asked of one face, though it is built as
        // the halves of a cone: they may stand apart along the cone's seam, wall to wall, as the face's own ends do there
        if (options.CheckResult && faces.Length > 1 && made.TryGetValue(out ShapeWithHistory<Solid>? whole) && CheckFacesMeet(whole.Shape, cancellationToken) is { } folded)
        {
            made = folded.IsError ? Result<ShapeWithHistory<Solid>>.Invalid(whole, folded, made.Diagnostics)
                : Result<ShapeWithHistory<Solid>>.Success(whole, [.. made.Diagnostics, folded]);
        }
        return made;
    }

    // The thickening as OCCT builds it, checked. One that isn't valid, or reaches too far, where a face comes to a cone's apex
    // is built again with each such cone split in two along a meridian, where splitAtApexes, as OCCT can't close a whole turn
    // of a cone at its own tip with mitred joins but builds each half (decision 2709). Internal for the tests, which turn the
    // split off to reach offset.cone-apex
    internal static Result<ShapeWithHistory<Solid>> Thickened(Shape s, double thickness, OffsetOptions options, IProgress<double>? progress,
                                                 CancellationToken cancellationToken, bool splitAtApexes)
    {
        if (s.AllFaces().Length < 2)
        {
            return Thickened(s, thickness, options, progress, cancellationToken, splitAtApexes, slightBends: false, out _);
        }
        // Decision 88802: slight bends between curved faces are joined as bends, and closed by a tolerance, as OCCT does, only where
        // that fails; a sheet made only to a tolerance far past the one asked says so, as an offset does (decision 3146)
        Result<ShapeWithHistory<Solid>> made = Thickened(s, thickness, options, progress, cancellationToken, splitAtApexes, slightBends: true, out bool bent);
        if (made.IsFailure && bent)
        {
            made = Thickened(s, thickness, options, progress, cancellationToken, splitAtApexes, slightBends: false, out _);
        }
        return made.TryGetValue(out ShapeWithHistory<Solid>? built) && ToleranceGrown(s, built.Shape, options.Tolerance, "The thickened solid") is { } grown
            ? Result<ShapeWithHistory<Solid>>.Success(built, [.. made.Diagnostics, grown])
            : made;
    }

    private static Result<ShapeWithHistory<Solid>> Thickened(Shape s, double thickness, OffsetOptions options, IProgress<double>? progress,
                                                 CancellationToken cancellationToken, bool splitAtApexes, bool slightBends, out bool bent)
    {
        bool found = false;
        Result<ShapeWithHistory<Solid>> made = EngineOperation.Run<Solid>(range =>
        {
            if (OffsetLimits.PointUnread(s, thickness, [], "The thickened solid") is { } unread)
            {
                return new EngineOutcome(false, static () => default, Failure: unread);
            }
            if (OffsetLimits.NotStraight(s, thickness, options.Join, options.Tolerance, [], "The thickened solid") is { } notStraight)
            {
                return new EngineOutcome(false, static () => default, Failure: notStraight);
            }
            var offset = new MakeOffset();
            // The skin, the only mode OCCT builds, and no removal of self-intersections, which it never does; OffsetShape and Thick pass the same
            offset.Initialize(s, thickness, options.Tolerance, OffsetMode.Skin, options.IntersectAllFaces, selfInter: false,
                              options.Join, thickening: true, options.RemoveInternalEdges);
            offset.GetAnalyse().SlightBendsApart = slightBends;
            Diagnostic? inexact = Straightened(() => offset.MakeOffsetShape(range), "The thickened solid");
            found = offset.GetAnalyse().SlightBendFound;
            if (inexact is { } notExact)
            {
                return new EngineOutcome(false, static () => default, Failure: notExact);
            }
            if (!offset.IsDone)
            {
                return new EngineOutcome(false, static () => default, Failure: StatusDiagnostics.ToDiagnostic(offset.Error()));
            }
            return new EngineOutcome(true, offset.Shape, MakerOutcome.HistoryOf(new OffsetHistory(offset), [s]));
        }, Failure, progress, cancellationToken, options.CheckResult ? "The thickened solid" : null);
        bent = found;
        // A shell of several faces can lose one that closes up, but not keep it; nothing may reach further than the thickness
        // can, given the joins and the shape's angles (decision 2709); and no face may be left out short of the thickness
        if (!options.CheckResult)
        {
            return made;
        }
        bool atApex = OffsetLimits.Apexes(s).Any();
        if (!made.TryGetValue(out ShapeWithHistory<Solid>? built))
        {
            // A cone whose seam isn't where its parameters start came out not valid ("Unorientable") rather than too far-reaching
            return splitAtApexes && atApex && made.TryGetInvalid(out _) && SplitAtApexes(s, thickness, options, cancellationToken) is { } rebuilt
                ? rebuilt
                : made;
        }
        const string what = "The thickened solid";
        if (s.AllFaces().Length > 1 && OffsetLimits.Remains(s, thickness, built.Shape, Images(built.History), what) is { } remains)
        {
            return Result<ShapeWithHistory<Solid>>.Invalid(built, remains, made.Diagnostics);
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
                : Result<ShapeWithHistory<Solid>>.Invalid(built, tooFar, made.Diagnostics);
        }
        // Nor hold more than the thickness times its faces' area (decision 3557)
        if (OffsetVolumes.ThickeningHolds(s, thickness, built.Shape, what) is { } tooMuch)
        {
            return Result<ShapeWithHistory<Solid>>.Invalid(built, tooMuch, made.Diagnostics);
        }
        Diagnostic? reachCheck = OffsetReach.Check(s, thickness, options.Join, built.Shape, [], OffsetReach.Kind.Thickening, what, cancellationToken);
        if (reachCheck is { IsError: true })
        {
            return Result<ShapeWithHistory<Solid>>.Invalid(built, reachCheck, made.Diagnostics);
        }
        // A thickening is an offset too, and across a cone's apex its faces can cross as an offset's can (a rounded taper's
        // shell thickened 0.3, mitred: 148.82 for 145.95), the halves included (decision 2817)
        if (Crossing(s, thickness, options.Join, [], built.Shape, built.History, what) is { } crossing)
        {
            return Result<ShapeWithHistory<Solid>>.Invalid(built, crossing, made.Diagnostics);
        }
        // Not checked for a face left out, and said so
        return reachCheck is null ? made : Result<ShapeWithHistory<Solid>>.Success(built, [.. made.Diagnostics, reachCheck]);
    }

    // The thickening of s with every face that comes to a cone's apex split in two by the plane through the cone's axis that
    // misses its seam, the halves thickened as a shell and their history carried back to the faces split; null where the split
    // or that thickening fails, or what it makes fails a check. Part of a turn is split through its middle, and where that fails
    // a quarter turn from its start, as a whole turn is: a turn a hair short of whole built only one way or the other, by where
    // it started (review 2)
    internal static Result<ShapeWithHistory<Solid>>? SplitAtApexes(Shape s, double thickness, OffsetOptions options, CancellationToken cancellationToken) =>
        SplitAtApexes(s, thickness, options, cancellationToken, atStart: false)
        ?? (OffsetLimits.Apexes(s).Any(static a => !WholeTurn(a.Face)) ? SplitAtApexes(s, thickness, options, cancellationToken, atStart: true) : null);

    // A whole turn is a face closed on itself along a seam, read from its edges, not its parameters: a turn a hair short of one
    // (2π − 5e-7) has two edges of its own (review 2)
    private static bool WholeTurn(Face face) => face.AllEdges().Any(e => global::Kerf.Engine.Topology.Brep.Tool.IsClosed(e, face));

    private static Result<ShapeWithHistory<Solid>>? SplitAtApexes(Shape s, double thickness, OffsetOptions options, CancellationToken cancellationToken, bool atStart)
    {
        BoundingBox box = s.BoundsOrThrow(optimal: false);
        double size = 2 * box.Minimum.DistanceTo(box.Maximum) + 1;
        var tools = new List<Shape>();
        foreach (var (face, cone) in OffsetLimits.Apexes(s))
        {
            // The plane holding the axis and, for a whole turn, the meridians a quarter turn either side of its seam, where its
            // parameters start: its normal is the cone's direction at that start. For part of a turn, the plane through the
            // meridian halfway across it (a quarter turn's own edges, a quarter turn from its start, would leave it whole), or
            // atStart as a whole turn's
            global::Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out _, out _);
            double across = atStart || WholeTurn(face) ? u0 : (u0 + u1) / 2 - Math.PI / 2;
            Vector3D seam = new Vector3D(cone.CoordinateSystem.XDirection) * Math.Cos(across) + new Vector3D(cone.CoordinateSystem.YDirection) * Math.Sin(across);
            var plane = new PlaneSurface(cone.Apex, new Direction3D(seam));
            if (!Face.FromSurface(plane, (new Interval(-size, size), new Interval(-size, size))).TryGetValue(out Face cut))
            {
                return null;
            }
            tools.Add(cut);
        }
        if (tools.Count == 0)
        {
            return null;
        }
        Result<ShapeWithHistory<Shape>> splitting = Kerf.Booleans.BooleanOperations.Split([s], tools, cancellationToken: cancellationToken);
        // A bug met turning the seams before the split (kerf.engine-fault carrying turning) is the failure given, never read
        // as "the halves can't be made" (the split lane's review 5, M1); any other failure, a bug met in the split itself too,
        // leaves the other ways of thickening, as before (review 6, S1)
        if (splitting.Diagnostics.FirstOrDefault(Kerf.Booleans.TurnedSeams.IsFault) is { } fault)
        {
            return Result<ShapeWithHistory<Solid>>.Failure(fault);
        }
        if (!splitting.TryGetValue(out ShapeWithHistory<Shape>? pieces))
        {
            return null;
        }
        var halves = pieces.Shape.AllFaces();
        if (halves.Length <= s.AllFaces().Length)
        {
            return null;
        }
        Result<ShapeWithHistory<Solid>> thick = Thickened(Shell.Create(halves), thickness, options, null, cancellationToken, splitAtApexes: false);
        if (!thick.TryGetValue(out ShapeWithHistory<Solid>? built))
        {
            return null;
        }
        return Result<ShapeWithHistory<Solid>>.Success(new ShapeWithHistory<Solid>(built.Shape, pieces.History.Then(built.History, keepsMakers: true)), thick.Diagnostics);
    }

    // The only way offset.cone-apex is made: always with what was made, which is wrong
    private static Result<ShapeWithHistory<Solid>> ConeApexFailure(ShapeWithHistory<Solid> built, Face face, Point3D apex, double thickness,
                                                        ImmutableArray<Diagnostic> diagnostics)
    {
        string where = LocalFrame.Said(apex, OffsetLimits.Number);
        var error = Diagnostic.Error(OffsetDiagnostics.ConeApex,
                                     $"The thickened solid is wrong: a conical face comes to a point at {where}, its apex, and the offset "
                                     + "couldn't be built across it, whole or split in two halves along the cone; it came out reaching "
                                     + $"further from the face than a thickening of {OffsetLimits.Number(Math.Abs(thickness))} can. A thick "
                                     + "cone can be made as one cone less another.")
                              .WithShapes([face]);
        return Result<ShapeWithHistory<Solid>>.Invalid(built, error, diagnostics);
    }

    // What became of a shape in an offset
    internal static Func<Shape, IEnumerable<Shape>> Images(ShapeHistory history) => s => history.Generated(s).Concat(history.Modified(s));

    private static Result<ShapeWithHistory<Shape>> OffsetShape(Shape s, double distance, OffsetOptions options, IProgress<double>? progress,
                                                    CancellationToken cancellationToken)
    {
        MakeOffset? engine = null;
        Result<ShapeWithHistory<Shape>> built = EngineOperation.Run<Shape>(range =>
        {
            if (OffsetLimits.PointUnread(s, distance, [], "The offset") is { } unread)
            {
                return new EngineOutcome(false, static () => default, Failure: unread);
            }
            if (OffsetLimits.NotStraight(s, distance, options.Join, options.Tolerance, [], "The offset") is { } notStraight)
            {
                return new EngineOutcome(false, static () => default, Failure: notStraight);
            }
            var offset = new MakeOffsetShape();
            if (Straightened(() => offset.PerformByJoin(s, distance, options.Tolerance, OffsetMode.Skin, options.IntersectAllFaces, selfInter: false,
                                                        options.Join, options.RemoveInternalEdges, range), "The offset") is { } notExact)
            {
                return new EngineOutcome(false, static () => default, Failure: notExact);
            }
            engine = offset.MakeOffset();
            return Made(offset, s, () => StatusDiagnostics.ToDiagnostic(offset.MakeOffset().Error()));
        }, Failure, progress, cancellationToken, options.CheckResult ? "The offset's result" : null);
        return Whole(built, engine, s, [], distance, options, isWall: false, reversed: false, "The offset's result", cancellationToken);
    }

    // Decision 89303: what was made; a failure where a room is proved lost, most often with the shells the engine threw away; or what was made with a
    // warning, where that couldn't be told. Asked of the result once it is frozen, as a classifier is kept only for a shape that is. Not of one that
    // isn't valid: a face turned the wrong way tells a point's side wrongly, and what a repair makes of it is asked in its turn (OffsetVolumes.CheckFaces)
    private static Result<ShapeWithHistory<T>> Whole<T>(Result<ShapeWithHistory<T>> built, MakeOffset? engine, Shape s, Face[] openings, double distance, OffsetOptions options,
                                             bool isWall, bool reversed, string what, CancellationToken cancellationToken)
        where T : struct, IShape<T>
    {
        if (!options.CheckResult || !built.TryGetValue(out ShapeWithHistory<T>? made))
        {
            return built;
        }
        Shape shape = made.Shape.AsShape();
        // Decision 96152: closed scraps of moved faces beside what is left, all of them nearer the surface than the distance
        IReadOnlyList<Face> dropped = engine?.DroppedFaces ?? [];
        if (!isWall && OffsetScraps.Cleared(s, distance, made, cancellationToken) is { } cleared)
        {
            dropped = [.. dropped, .. cleared.Scraps.SelectMany(static x => x.AllFaces())];
            made = cleared.Made;
            shape = made.Shape.AsShape();
            built = Result<ShapeWithHistory<T>>.Success(made, built.Diagnostics);
        }
        // Nothing left to have lost a room (decision 89310): refused with what was made, as the checks to come would
        if (distance < 0 && !isWall && OffsetVolumes.HoldsNothing(s, shape, what) is { } nothing)
        {
            return Result<ShapeWithHistory<T>>.Invalid(made, nothing, built.Diagnostics);
        }
        // Made without the engine, about plugs (decision 75003), it's asked everything, as a repaired one is
        return Lost(s, openings, distance, options.Join, dropped, reversed ? shape.Reversed() : shape, isWall, what, cancellationToken, remade: engine is null) switch
        {
            null => built,
            { IsError: true } lost => Result<ShapeWithHistory<T>>.Failure([lost, .. built.Diagnostics]),
            var untold => Result<ShapeWithHistory<T>>.Success(made, [.. built.Diagnostics, untold]),
        };
    }

    // What OffsetRooms says of a result, or a warning of why it couldn't
    internal static Diagnostic? Lost(Shape s, Face[] openings, double distance, JoinKind join, IReadOnlyList<Face> dropped, Shape result, bool isWall, string what,
                                    CancellationToken cancellationToken, bool remade = false)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        try
        {
            return OffsetRooms.Lost(s, openings, distance, join, dropped, result, isWall, what, cancellationToken, remade);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ExpectedFailures.Is(e) || e is Kerf.Engine.Foundation.UndecidedPointException)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Diagnostic.Warning(OffsetDiagnostics.Unverified, $"{what} couldn't be checked for a small gap filled in: {OperationDiagnostics.FromException(e)[0].Message}");
        }
    }

    // OCCT's thick solid, of the type asked for: a hollow solid is a solid, a thick solid whatever OCCT makes
    private static Result<ShapeWithHistory<T>> Thick<T>(Shape s, NCollection_List<Shape> faces, double thickness, OffsetOptions options, string what,
                                             bool first, IProgress<double>? progress, CancellationToken cancellationToken)
        where T : struct, IShape<T>
    {
        MakeOffset? engine = null;
        Result<ShapeWithHistory<T>> built = EngineOperation.Run<T>(range =>
        {
            // The openings aren't offset, so their way at a point doesn't matter
            if (OffsetLimits.PointUnread(s, thickness, [.. faces.Select(static f => (Face)f)], what) is { } unread)
            {
                return new EngineOutcome(false, static () => default, Failure: unread);
            }
            // Decision 75003: a flat opening with rounded edges, which the engine shuts. Not on a copy scaled after that failed: it makes no
            // more of one there, at twice the cost
            if (first && OffsetPlugs.Open(s, [.. faces.Select(static f => (Face)f)], thickness, options, cancellationToken) is { } plugged)
            {
                return plugged;
            }
            if (OffsetLimits.NotStraight(s, thickness, options.Join, options.Tolerance, [.. faces.Select(static f => (Face)f)], what) is { } notStraight)
            {
                return new EngineOutcome(false, static () => default, Failure: notStraight);
            }
            var thick = new MakeThickSolid();
            if (Straightened(() => thick.MakeThickSolidByJoin(s, faces, thickness, options.Tolerance, OffsetMode.Skin, options.IntersectAllFaces,
                                                              selfInter: false, options.Join, options.RemoveInternalEdges, range), what) is { } notExact)
            {
                return new EngineOutcome(false, static () => default, Failure: notExact);
            }
            // Decision 3740: an opening the engine left shut by a lid of no thickness is opened, or the wall refused
            engine = thick.MakeOffset();
            return OffsetLids.Open(Made(thick, s, () => OpenShell(thick.MakeOffset(), what) ?? GaveItsInput(thick.MakeOffset(), what) ?? KeptApart(thick.MakeOffset(), s, faces, thickness, what) ?? Unbuilt(thick.MakeOffset())), s,
                                   [.. faces.Select(static f => (Face)f)], thickness, options.Join, what);
        }, Failure, progress, cancellationToken, options.CheckResult ? what : null);
        return Whole(built, engine, s, [.. faces.Select(static f => (Face)f)], thickness, options, isWall: !faces.IsEmpty(), reversed: faces.IsEmpty() && thickness > 0, what, cancellationToken);
    }

    // Decision 89307: the engine's "not connected" on a solid that is one shell said as what it is: the faces kept hang together
    // only through the openings, so their wall would be several pieces
    private static Diagnostic? KeptApart(MakeOffset offset, Shape s, NCollection_List<Shape> faces, double distance, string what)
    {
        if (offset.Error() != global::Kerf.Engine.Offsets.Error.NotConnectedShell || faces.IsEmpty())
        {
            return null;
        }
        Face[][] groups = OffsetSlabs.Groups(s, [.. faces.Select(static f => (Face)f)]);
        if (groups.Length < 2)
        {
            return null;
        }
        Face one = groups[0][0];
        return Diagnostic.Error(OffsetDiagnostics.NotConnectedShell,
                distance > 0 ? OffsetSlabs.Outwards(what) : $"{what} couldn't be made: with its openings taken away, the faces kept fall into {groups.Length} groups that share no edge with each other (the smallest of {groups[0].Length}, {OffsetReach.Describe(one)} among them), and the ways there are of making the wall of each came to nothing right.")
            .WithShapes([one]).WithValue("groups", groups.Length);
    }

    // Decision 3555: a thick solid the engine couldn't build for no reason it names (offset.failed) says which of the offset's
    // faces were left without a boundary, as the other two failures of a thick solid do; any other status is as it was
    private static Diagnostic? Unbuilt(MakeOffset offset) =>
        StatusDiagnostics.ToDiagnostic(offset.Error()) is { } status && status.Code == OffsetDiagnostics.Failed
            ? (status with { Message = status.Message + WithoutLoops(offset) }).WithValue("faces-without-loops", offset.SourcesWithoutLoops.Count)
            : StatusDiagnostics.ToDiagnostic(offset.Error());

    // Decision 3551: a thick solid refused for having come out as its input, said so, where OCCT's status says only an unknown
    // error (offset.failed, as any build that made nothing usable)
    private static Diagnostic? GaveItsInput(MakeOffset offset, string what) =>
        offset.GaveItsInput
            ? Diagnostic.Error(OffsetDiagnostics.Failed,
                $"{what} couldn't be built: the offset of its faces was left out, and what was made was the input itself (as many faces and the same volume), not a wall.{WithoutLoops(offset)}")
                .WithValue("faces-without-loops", offset.SourcesWithoutLoops.Count)
            : null;

    // Decision 3555: the offset faces that came out of loop building with no boundary, named in a failure's message by what
    // they are the offsets of, with a place to look; nothing where there were none
    internal static string WithoutLoops(MakeOffset offset)
    {
        IReadOnlyList<Shape> sources = offset.SourcesWithoutLoops;
        if (sources.Count == 0)
        {
            return "";
        }
        int faces = sources.Count(static s => s.Type == ShapeKind.Face), edges = sources.Count(static s => s.Type == ShapeKind.Edge);
        int vertices = sources.Count - faces - edges;
        List<string> kinds = [];
        if (faces > 0)
        {
            kinds.Add(FormattableString.Invariant($"the offset{(faces == 1 ? "" : "s")} of {faces} face{(faces == 1 ? "" : "s")}"));
        }
        if (edges > 0)
        {
            kinds.Add(FormattableString.Invariant($"the round join{(edges == 1 ? "" : "s")} along {edges} edge{(edges == 1 ? "" : "s")}"));
        }
        if (vertices > 0)
        {
            kinds.Add(FormattableString.Invariant($"the round join{(vertices == 1 ? "" : "s")} at {vertices} corner{(vertices == 1 ? "" : "s")}"));
        }
        string near = "";
        try
        {
            BoundingBox box = sources[0].BoundsOrThrow(optimal: false);
            if (!box.IsEmpty)
            {
                Point3D p = new(0.5 * (box.Minimum.X + box.Maximum.X), 0.5 * (box.Minimum.Y + box.Maximum.Y), 0.5 * (box.Minimum.Z + box.Maximum.Z));
                near = FormattableString.Invariant($", the first near {LocalFrame.Said(p, "G6")}");
            }
        }
        catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
        {
        }
        return FormattableString.Invariant($" {sources.Count} of the offset's faces came out with no boundary and stayed untrimmed ({string.Join(", ", kinds)}{near}).");
    }

    // Decision 2969: a thick solid whose walls and kept faces were glued into a shell that isn't closed, said with its free
    // edges, where OCCT's status says only an unknown error
    private static Diagnostic? OpenShell(MakeOffset offset, string what)
    {
        if (offset.OpenShellEdges is not { Count: > 0 } open)
        {
            return null;
        }
        string near = "";
        if (open[0].TryGetCurve(out Curve3D? curve, out Interval range) && curve is not null)
        {
            Point3D p = curve.Value(0.5 * (range.Minimum + range.Maximum));
            near = FormattableString.Invariant($", one near {LocalFrame.Said(p, "G6")}");
        }
        return Diagnostic.Error(OffsetDiagnostics.ShellOpen, FormattableString.Invariant(
            $"{what} couldn't be built: the shell its offset walls and kept faces were glued into is open along {open.Count} edge{(open.Count == 1 ? "" : "s")} met by one face{near}, so it doesn't enclose a solid.{WithoutLoops(offset)}"))
            .WithValue("edges", open.Count)
            .WithValue("faces-without-loops", offset.SourcesWithoutLoops.Count);
    }

    // Decision 2898: a mitred offset whose face couldn't be carried on straight exactly (GeomLib's StraightNotExactException,
    // past the checks NotStraight makes beforehand) is refused as NotStraight refuses, never built on an approximation
    private static Diagnostic? Straightened(Action build, string what)
    {
        try
        {
            build();
            return null;
        }
        catch (global::Kerf.Engine.Geometry.Library.StraightNotExactException)
        {
            return Diagnostic.Error(OffsetDiagnostics.MiterNotStraight,
                $"{what} couldn't be built with mitred joins: a face curved across an edge where it must be carried on "
                + "straight, along its tangent, couldn't be carried on exactly (its offset has no exact form there, and none "
                + "within the tolerance). It is refused rather than built approximately. Round joins build it.");
        }
    }

    // What an offset or thick solid left. OCCT's join can be done and leave no shape (a prism whose one side face meets itself at
    // a corner, decision 2634): that fails, saying so, where it was a success holding a null shape
    private static EngineOutcome Made(MakeShape maker, Shape s, Func<Diagnostic?> status) =>
        maker.IsDone && maker.Shape().IsDefault
            ? new EngineOutcome(false, static () => default, Failure: status() ?? NoShape)
            : MakerOutcome.Done(maker, [s], status);

    private static readonly Diagnostic NoShape = Diagnostic.Error(OffsetDiagnostics.Failed, "The offset couldn't be built: it made no shape.");

    // Round joins at an apex can fail, or give nonsense, where mitres give the right solid (decision 1938): the options to try again
    // with, or null. Moved inwards, past a convex edge, the two joins make the same solid.
    private static OffsetOptions? MitredInstead(Shape s, OffsetOptions options, CancellationToken cancellationToken) =>
        options.Join == JoinKind.Arc && !cancellationToken.IsCancellationRequested && HasApex(s)
            ? options with { Join = JoinKind.Intersection }
            : null;

    // Moved inwards, a solid with no concave edge has the same offset by either join (decision 87904), but where a curved face's wall is
    // carried on to an opening it doesn't meet squarely, as a mitre carries it straight: the options to try again with where mitred joins failed or came out
    // wrong, or null
    private static OffsetOptions? RoundInstead(Shape s, IReadOnlyCollection<Face> openings, double distance, OffsetOptions options, CancellationToken cancellationToken) =>
        options.Join == JoinKind.Intersection && distance < 0 && !cancellationToken.IsCancellationRequested && s.AllSolids().Length > 0 && !OffsetReach.AnyConcave(s) && !OffsetWalls.Curves(s.AllFaces(), openings)
            ? options with { Join = JoinKind.Arc }
            : null;

    // The operation run on s or, where a face of s is placed by a reflection (a placement that mirrors, which only data
    // holds since decision 3659), on s mirrored as Mirrored mirrors it: OCCT's offset read such a face's normals against its
    // material the wrong way round and gave valid solids inside out or of the wrong size, and Kerf measures such a solid's volume
    // as negative (decision 2817). The shape's own placement, and that of each part of a compound, is applied to its geometry
    // (Transformed with copyGeometry, which mirrors faces' normals with them); a reflection deeper in (a face's own, in a shell
    // or solid) is refused, as applying it there would part the face from its neighbours. The operation is given the shape it
    // runs on and what each of s's faces is in it; its history and the shapes its diagnostics name are carried back to s's own
    private static Result<ShapeWithHistory<T>> Unmirrored<T>(Shape s, Func<Shape, Func<Shape, Shape>, Result<ShapeWithHistory<T>>> operation)
        where T : struct, IShape<T> =>
        // Kerf (decision 3010): the whole operation, its checks among it, inside the scope every public boundary opens, so a
        // measure or a point a check needs that couldn't be had is its failure, never a throw
        InexactFits.Watched(() => UnmirroredCore(s, operation));

    private static Result<ShapeWithHistory<T>> UnmirroredCore<T>(Shape s, Func<Shape, Func<Shape, Shape>, Result<ShapeWithHistory<T>>> operation)
        where T : struct, IShape<T>
    {
        if (!s.AllFaces().Any(Reflected))
        {
            return operation(s, static face => face);
        }
        var plainOf = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        Face reflected = s.AllFaces().First(Reflected);
        if (Plain(s) is not { } plain || plain.AllFaces().FirstOrDefault(Reflected) is { IsDefault: false })
        {
            return Result<ShapeWithHistory<T>>.Failure([Diagnostic.Error(DiagnosticCode.InvalidInput,
                "A face is placed by a reflection inside the shape (its own placement, in a shell or solid), which an offset can't "
                + "apply without parting it from its neighbours: mirror the face or its shell with Mirrored, which mirrors its "
                + "geometry, before putting it in the shape.").WithShapes([reflected])]);
        }
        // Each part placed by a reflection is mirrored on its own, so a part that is in the shape twice, or shares a face, an
        // edge or a vertex with another, would come apart into two copies (review 2: a compound of one reflected solid twice)
        if (!Paired(s, plain, plainOf) || plainOf.Values.Distinct(ShapeHasher.Instance).Count() != plainOf.Count)
        {
            return Result<ShapeWithHistory<T>>.Failure([Diagnostic.Error(DiagnosticCode.InvalidInput,
                "A part of the shape placed by a reflection is in it more than once, or shares faces, edges or vertices with "
                + "another part, which an offset can't mirror without parting the copies: mirror the parts with Mirrored, which "
                + "mirrors their geometry, before putting them in the shape.").WithShapes([reflected])]);
        }
        var givenOf = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        foreach (var (given, made) in plainOf)
        {
            givenOf[made] = given;
        }
        Result<ShapeWithHistory<T>> result = operation(plain, face => plainOf[face]);
        ImmutableArray<Diagnostic> diagnostics = [.. result.Diagnostics.Select(d => d.Shapes.IsEmpty ? d : d.WithShapes(d.Shapes.Select(x => givenOf.GetValueOrDefault(x, x))))];
        if (result.TryGetValue(out ShapeWithHistory<T>? built))
        {
            return Result<ShapeWithHistory<T>>.Success(new ShapeWithHistory<T>(built.Shape, Carried(plainOf, built.Shape.AsShape(), built.History)), diagnostics);
        }
        return result.TryGetInvalid(out ShapeWithHistory<T>? invalid)
            ? Result<ShapeWithHistory<T>>.Invalid(new ShapeWithHistory<T>(invalid.Shape, Carried(plainOf, invalid.Shape.AsShape(), invalid.History)), diagnostics)
            : Result<ShapeWithHistory<T>>.Failure(diagnostics);

        // A face whose placement, with its surface's, mirrors
        static bool Reflected(Face face)
        {
            global::Kerf.Engine.Topology.Brep.Tool.Surface(face, out Placement placement);
            return placement.Transform.IsNegative;
        }
    }

    // The operation's history read for the shape given: each given sub-shape stands for its mirror copy, and has what the
    // operation says of the copy. Where it says nothing, the copy is in the result as it was only if it is a sub-shape of it (a
    // hollow's skin, a thickening's face); otherwise (an offset's faces, which OCCT doesn't say it removed) the given sub-shape
    // has no image, as the mirror image's own doesn't (review 2: every face of a reflected box offset was Modified into a copy
    // the result didn't hold)
    private static ShapeHistory Carried(Dictionary<Shape, Shape> plainOf, Shape result, ShapeHistory history)
    {
        var held = new HashSet<Shape>(ShapeHasher.Instance);
        Hold(result);
        var entries = new List<ShapeHistoryEntry>();
        foreach (var (given, copy) in plainOf)
        {
            IReadOnlyList<Shape> modified = history.Modified(copy);
            if (modified.Count > 0)
            {
                entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Modified, [.. modified]));
            }
            else if (held.Contains(copy))
            {
                entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Modified, [copy]));
            }
            IReadOnlyList<Shape> generated = history.Generated(copy);
            if (generated.Count > 0)
            {
                entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Generated, [.. generated]));
            }
            if (history.IsRemoved(copy))
            {
                entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Removed, []));
            }
        }
        return ShapeHistory.Create(entries);

        void Hold(Shape shape)
        {
            if (!held.Add(shape))
            {
                return;
            }
            for (var it = new Iterator(shape, cumOri: false, cumLoc: true); it.More(); it.Next())
            {
                Hold(it.Value());
            }
        }
    }

    // The shape with its placement applied to its geometry where it mirrors, and each part of a compound so, or null where that
    // couldn't be done
    private static Shape? Plain(Shape s)
    {
        Placement at = s.Placement;
        Shape inner = s.Located(new Placement());
        if (inner.Type == ShapeKind.Compound)
        {
            var parts = new List<Shape>();
            for (var it = new Iterator(inner, cumOri: false, cumLoc: false); it.More(); it.Next())
            {
                if (Plain(it.Value()) is not { } part)
                {
                    return null;
                }
                parts.Add(part);
            }
            inner = Compound.Create(parts).AsShape().Oriented(inner.Orientation);
        }
        if (!at.Transform.IsNegative)
        {
            return inner.Located(at);
        }
        return inner.Transformed(at.Transform, copyGeometry: true).TryGetValue(out ShapeWithHistory<Shape>? mirrored) ? mirrored.Shape : null;
    }

    // Each sub-shape of given paired with the one in the same place in made, which has the same structure; false where it
    // hasn't, or where a sub-shape given twice (shared) isn't made one
    private static bool Paired(Shape given, Shape made, Dictionary<Shape, Shape> pairs)
    {
        if (given.Type != made.Type || (pairs.TryGetValue(given, out Shape before) && !before.IsSame(made)))
        {
            return false;
        }
        pairs[given] = made;
        var g = new Iterator(given);
        var m = new Iterator(made);
        for (; g.More() && m.More(); g.Next(), m.Next())
        {
            if (!Paired(g.Value(), m.Value(), pairs))
            {
                return false;
            }
        }
        return !g.More() && !m.More();
    }

    // The error if the result's faces cross, or null. Across a cone's apex OCCT's offset can run the offset cone on past a face
    // it should meet, to its own tip: a valid solid whose faces cross, of a size the other checks pass (a rounded taper offset
    // 0.3 whole, mitred: 741.07 for 738.19). So where the input has such an apex, the result is checked for faces that cross
    // (OCCT's self-interference check, decision 2817): only the faces the apex's faces became and those whose boxes meet
    // theirs, as the check costs about as much as a Boolean of the whole result (twice the offset itself, for a plate of 232
    // faces with one drill-pointed hole), and only a crossing with an offset cone is looked for
    private static Diagnostic? Crossing(Shape input, double distance, JoinKind join, IReadOnlyCollection<Face> openings, Shape result,
                                        ShapeHistory history, string what)
    {
        // Every face whose offset is cut or carried on at a point it comes to, not only a cone's side: a crater of revolution and a
        // loft to a point came out with faces crossing (review 3), and mitred, a loft of coaxial circles read away from its axis
        // (review 4); not the openings, which aren't offset
        Face[] apexes = [.. OffsetLimits.Pointed(input, distance, join, openings)];
        if (apexes.Length == 0)
        {
            return null;
        }
        Shape near = NearImages(apexes, result, history) ?? result;
        var check = new global::Kerf.Engine.Booleans.Api.Check(near, bTestSE: false, bTestSI: true);
        // OCCT's check also reports sub-shapes that coincide (a cone made whole from its surface away from its seam comes out
        // with the seam's two strips back to back, its volume exact): only those apart are faces crossing
        return check.InternalResult().Any(static fault => fault.GetCheckStatus() != global::Kerf.Engine.Booleans.CheckStatus.SelfIntersect
                                                          || !Coincide([.. fault.InternalGetFaultyShapes1(), .. fault.InternalGetFaultyShapes2()]))
            ? Diagnostic.Error(DiagnosticCode.InvalidResult, OffsetLimits.Apexes(input).Any()
                ? $"{what} is wrong: its faces cross each other where an offset cone runs on towards its apex."
                : $"{what} is wrong: its faces cross each other near a point a face comes to.")
            : null;
    }

    // Whether the shapes a fault names lie on each other, to a hundred times the confusion tolerance (not their own tolerances,
    // which a wrong offset inflates to close its gaps), at their vertices and edges' midpoints. A fault naming one shape (OCCT's
    // checker names one where a shape interferes with itself) or more than two is not a coincidence, and counts (review 2)
    private static bool Coincide(Shape[] shapes)
    {
        if (shapes.Length != 2)
        {
            return false;
        }
        return On(shapes[0], shapes[1]) && On(shapes[1], shapes[0]);

        static bool On(Shape from, Shape to)
        {
            var distance = new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape();
            distance.LoadS2(to);
            var points = new List<Point3D>(from.AllVertices().Select(static v => v.Point));
            foreach (Edge edge in from.AllEdges())
            {
                if (!edge.IsDegenerate && edge.TryGetCurve(out Curve3D? curve, out Interval range) && curve is not null)
                {
                    points.Add(curve.Value((range.Minimum + range.Maximum) / 2));
                }
            }
            foreach (Point3D point in points)
            {
                distance.LoadS1(Vertex.VertexAt(point));
                if (!distance.Perform() || !distance.IsDone || distance.Value() > 100 * Tolerances.Linear)
                {
                    return false;
                }
            }
            return true;
        }
    }

    // The result's faces that the faces given, their vertices and their degenerate edges became (a round tip's sphere comes from
    // the apex's vertex, not its face: review 2), with every face of it whose box meets theirs, as a compound; null where the
    // history names none of them, or every face is near
    private static Shape? NearImages(Face[] faces, Shape result, ShapeHistory history)
    {
        var images = new List<Face>();
        var from = new List<Shape>();
        foreach (Face face in faces)
        {
            from.Add(face);
            from.AddRange(face.AllVertices().Select(static v => (Shape)v));
            from.AddRange(face.AllEdges().Where(static e => e.IsDegenerate).Select(static e => (Shape)e));
        }
        foreach (Shape shape in from)
        {
            foreach (Shape image in history.Modified(shape).Concat(history.Generated(shape)))
            {
                images.AddRange(image.AllFaces());
            }
        }
        if (images.Count == 0)
        {
            return null;
        }
        BoundingBox box = BoundingBox.Of([.. images.Select(static f => f.BoundsOrThrow(optimal: false)).Where(static b => !b.IsEmpty).SelectMany(static b => new[] { b.Minimum, b.Maximum })]);
        var all = result.AllFaces();
        double tolerance = all.Max(static f => Math.Max(Tolerances.Linear, global::Kerf.Engine.Topology.Brep.Tool.Tolerance(f)));
        box = box.Enlarged(10 * tolerance);
        Face[] near = [.. all.Where(f => f.BoundsOrThrow(optimal: false) is { IsEmpty: false } b && b.Intersects(box))];
        return near.Length == all.Length ? null : Compound.Create(near.Select(static f => (Shape)f));
    }

    // A face of s that is part of a cone and comes to its apex, found one way for the crossing check, the split and the reach
    // (OffsetLimits.Apexes: a vertex at the apex; review 2 found the check asking for a degenerate edge instead)
    private static bool HasApex(Shape s) => OffsetLimits.Apexes(s).Any();

    private static Diagnostic JoinWarning(Diagnostic wrong) =>
        Diagnostic.Warning(OffsetDiagnostics.JoinChanged, "Made with mitred joins, not the round ones asked for, which failed: "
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
        if (!(Math.Abs(value) > Tolerances.Linear) || double.IsInfinity(value))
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
