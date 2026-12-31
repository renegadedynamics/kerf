// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether an offset of a solid has the size its input allows (decision 1918). An offset can give a shape every check calls
/// valid and that's nonsense: a cone offset inwards by 1, with its apex, had a volume of 3.7e101 and reported success.
/// </summary>
/// <remarks>
/// Moving every face inwards can only remove material, and outwards can only add it, so the result's volume is on one side of
/// the input's. Its box lies inside the input's box grown by the distance, by a factor that allows for a loose box and for the
/// point of a mitre: an apex of half-angle 0.1 degrees moves 573 times the distance. What it adds or takes away holds no
/// more than the distance times the area of the faces bounding it (decision 3557) and, with round joins, no less than the
/// distance times the area of its planar faces that distance from the input (decision 3693; a wall's, where its openings are
/// known and planar, here, else in <see cref="CheckFaces"/>). There's no rule for what isn't a solid.
/// Public, as <c>BooleanVolumes</c> is, for <c>Kerf.Modeling</c>, on the public API alone, which repairs an invalid offset and
/// then checks what the repair made.
/// </remarks>
public static class OffsetVolumes
{
    /// <summary>
    /// Which of some points are shown to be in a mitre of a wall made with mitred joins (decision 89304): within the thickness of the
    /// surfaces, run on, of both faces of a sharp edge, and before both, though it may be further from every face. Never a point of a
    /// room, as no wall holds one. Public, as the others here are, for Kerf.Modeling's own check of a wall.
    /// </summary>
    /// <param name="input">The solid.</param>
    /// <param name="distance">How far the wall goes: outwards when positive.</param>
    /// <param name="openings">The faces left open.</param>
    /// <param name="points">The points.</param>
    /// <param name="tolerance">How far off a surface's offset a point may be and count as on it.</param>
    /// <exception cref="ArgumentNullException"><paramref name="openings"/> or <paramref name="points"/> is null.</exception>
    public static IReadOnlyList<bool> InMitres(Shape input, double distance, IReadOnlyCollection<Face> openings, IReadOnlyList<Point3D> points, double tolerance)
    {
        KernelArgumentNullException.ThrowIfNull(openings);
        KernelArgumentNullException.ThrowIfNull(points);
        try
        {
            var walls = new OffsetWalls(input, [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))], openings, distance, JoinKind.Intersection);
            return [.. points.Select(p => walls.InMitre(p, tolerance))];
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ExpectedFailures.Is(e))
        {
            // None is shown to be, so each is held to the thickness, and a wall that has one is refused
            return new bool[points.Count];
        }
    }

    // As BooleanVolumes measures, for the same reason (decision 1802)
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // How far past a rule, for the input's volume, a result may be: integration's error, as decision 1861 measured it for Booleans
    private const double MarginOfVolume = 1e-4;

    // A box of curved faces can be larger than they are, by this much of its diagonal
    private const double LooseBox = 0.25;

    // Round joins stay within the distance, 
    private const double GrowthOfArc = 3;

    // Sharp joins go as far as their mitre
    private const double GrowthOfMitre = 1000;

    /// <summary>The error if <paramref name="result"/> can't be an offset of <paramref name="input"/>, or null; <c>measurement.accuracy-unconfirmed</c>
    /// where a volume or centre it needs couldn't be confirmed to its precision (decision 2460); <c>offset.join-refused</c> for a
    /// join no offset builds (<see cref="JoinKind.Tangent"/>); <c>kerf.invalid-result</c> where an edge with a tolerance larger than the distance really
    /// lies off a face it bounds, as <see cref="CheckEdges"/> asks (decision 189901).</summary>
    /// <param name="input">The shape.</param>
    /// <param name="distance">How far: outwards when positive.</param>
    /// <param name="join">The join, which says how far a corner can go.</param>
    /// <param name="result">What came of it.</param>
    /// <param name="operationName">What to call it.</param>
    /// <param name="isWall">A hollow solid: it holds less than a whole offset, so outwards there is no lower limit; inwards it must hold less than its input.</param>
    public static Diagnostic? Check(Shape input, double distance, JoinKind join, Shape result, string operationName, bool isWall = false) =>
        // Decision 189901: asked of what a repair made, whose edges' tolerances can hide a gap
        CheckEdges(input, distance, result, operationName)
        ?? Check(input, distance, join, result, operationName, isWall, openings: null);

    /// <summary>As the public <see cref="Check(Shape, double, JoinKind, Shape, string, bool)"/>; a wall's
    /// <paramref name="openings"/>, where known, let it hold the wall to decision 3693's lower bound with the volume it
    /// measures anyway (where they aren't, <see cref="CheckFaces"/> does, measuring it again).</summary>
    internal static Diagnostic? Check(Shape input, double distance, JoinKind join, Shape result, string operationName, bool isWall,
                                      IReadOnlyCollection<Face>? openings)
    {
        if (OffsetOperations.Refused(join, nameof(join)) is { } refused)
        {
            return refused;
        }
        // A volume or center it needs that couldn't be confirmed, a point it needs that the classifier couldn't decide (decision
        // 2941), or a fit kept past its tolerance where nothing watches (decision 3008): it can't vouch for the result, so that
        // is its verdict
        return ExpectedFailures.Verdict((input, distance, join, result, operationName, isWall, openings),
            static a => Checked(a.input, a.distance, a.join, a.result, a.operationName, a.isWall, a.openings));
    }

    /// <summary>Whether an edge of <paramref name="result"/>, an offset or a wall of <paramref name="input"/>, really lies off a face it bounds: the error
    /// <c>kerf.invalid-result</c>, with how far off and the edge's tolerance as its values <c>gap</c> and <c>tolerance</c>, or null (decision 189901).</summary>
    /// <remarks>
    /// <para>The validity check holds an edge to its own tolerance, and a repair can raise that to hide a gap. An edge with a tolerance larger than the
    /// distance, and than any edge's or corner's of the input, is measured against each face it bounds, and is wrong where it lies more than a twentieth
    /// of the distance off one. Nothing else is asked: neither the result's size nor whether a face was left out.</para>
    /// <para><see cref="Check(Shape, double, JoinKind, Shape, string, bool)"/> and <see cref="CheckFaces"/> ask this too, first. It is for a result their
    /// other rules don't suit: a closed hollow, whose room may be as small as it likes.</para>
    /// </remarks>
    /// <param name="input">The shape.</param>
    /// <param name="distance">How far: outwards when positive.</param>
    /// <param name="result">What came of it.</param>
    /// <param name="operationName">What to call it.</param>
    /// <param name="cancellationToken">Stops the check.</param>
    public static Diagnostic? CheckEdges(Shape input, double distance, Shape result, string operationName, CancellationToken cancellationToken = default) =>
        ExpectedFailures.Verdict((input, distance, result, operationName, cancellationToken),
            static a => OffsetSeams.Parted(a.input, a.result, a.distance, a.operationName, a.cancellationToken));

    /// <summary>
    /// Whether <paramref name="result"/>, an offset of the solid <paramref name="input"/> by <paramref name="distance"/> with
    /// <paramref name="join"/> joins and <paramref name="openings"/> (its own faces) left open, left out the offset of a face or
    /// edge of it, or lost material an offset keeps: the error <c>offset.face-left-out</c> naming them
    /// (<see cref="OffsetDiagnostics.FaceLeftOut"/>); null if nothing was found; or, where nothing could be tried, the warning
    /// <c>offset.unverified</c> (<see cref="OffsetDiagnostics.Unverified"/>) saying why, never null.
    /// </summary>
    /// <remarks>
    /// <para><b>What is tried.</b> Each face of the input but the openings, at the points of a 3 × 3 grid of its parameters that
    /// are inside it, and for an offset with no openings each edge between two faces at three points along it (along the sum of
    /// the two faces' normals). From each point a segment runs along the normal, the way the faces move, from just behind the
    /// face to a little short of the distance (by 2% of it, or a hundred times the faces' largest tolerance if that's more).</para>
    /// <para><b>What makes it wrong.</b> An offset: a face of the result crossing a segment (inwards, material nearer a face than
    /// the distance; outwards, a gap within it); the point just behind the face on the wrong side of the result (inside it
    /// moved inwards, outside it moved outwards); and, moved inwards, a point a little past the distance along a face's normal
    /// not in the result, where that point is shown to be further than the distance from every face of the input (by the
    /// faces' boxes, and the distance to a plane, cylinder, cone, sphere or torus) with no face between it and the face: such a
    /// point is in every offset inwards with round joins, and with mitred joins too where no edge of the input is concave
    /// (inwards a mitre takes more only at a concave edge), so with mitred joins and a concave edge that part isn't tried. A
    /// wall (some openings): its faces crossing a segment anywhere the input's don't, or not where they do, and the point just
    /// behind the face inside it. A side is found from a ray's crossings out past the result's box, and confirmed by the solid
    /// classifier before anything is called wrong.</para>
    /// <para><b>A gap along an edge.</b> An edge of the result with a tolerance larger than the distance, and than the input's own, is measured
    /// against its faces, and is wrong where it really lies off one (decision 189901): <c>kerf.invalid-result</c>. Asked first, and of every result.</para>
    /// <para><b>What it can't see.</b> Only those points are tried, so a pass is no proof: a feature smaller than the spacing of
    /// the grid, a face whose grid points all fall outside it, a point whose side is uncertain (a ray through an edge or
    /// tangent to a face), material missing near a freeform face or within the distance of a face, and material kept further
    /// than the distance outside an offset outwards all pass. A wall made outwards isn't tried where it ends, at its
    /// openings: a segment that comes within 2% of the distance of a planar opening's plane, or within the distance of any
    /// other opening's box.</para>
    /// <para><b>A wall too thin.</b> With round joins and every opening planar, a wall must also hold at least its thickness
    /// times the area of its planar faces that lie on no plane of the input's faces and touch none of its edges, less 2%
    /// (decision 3693): those are its faces the thickness from the input, each sweeping a prism of that volume back to it.
    /// A wall half as thick as asked fails it, with <c>kerf.invalid-result</c>, wherever its segments can't be tried. With
    /// mitred joins, an opening that isn't planar or no such planar face, that bound isn't tried.</para>
    /// <para><b>Where nothing is tried</b> it says so, with <c>offset.unverified</c>: the input has no solid, the result has
    /// none, the distance is no more than about 120 times the faces' largest tolerance (the edges' don't count: a repair can
    /// make them large), or no point of any face could be tried; and for a wall, naming them, faces none of whose points
    /// could be tried for being within reach of an opening, whose wall's thickness isn't known.</para>
    /// <para><b>The skin only.</b> The rules are those of the skin offset, a side of the shape, which is the only offset Kerf
    /// builds (OCCT's has no other): a result made another way, such as a pipe round an open shape or both sides of it, isn't
    /// what they judge.</para>
    /// <para>Public, as <see cref="Check(Shape, double, JoinKind, Shape, string, bool)"/> is, for Kerf.Modeling, which repairs an invalid offset and must check the repair.</para>
    /// </remarks>
    /// <param name="input">The solid.</param>
    /// <param name="distance">How far: outwards when positive.</param>
    /// <param name="join">The joins it was made with, which say what it must keep inwards; a join no offset builds
    /// (<see cref="JoinKind.Tangent"/>) gives <c>offset.join-refused</c>.</param>
    /// <param name="result">What came of it, the right way out.</param>
    /// <param name="openings">The faces left open: none for an offset, some for a wall.</param>
    /// <param name="operationName">What to call it.</param>
    /// <param name="cancellationToken">Stops the check.</param>
    /// <exception cref="ArgumentNullException"><paramref name="openings"/> is null.</exception>
    public static Diagnostic? CheckFaces(Shape input, double distance, JoinKind join, Shape result, IReadOnlyCollection<Face> openings, string operationName,
                                         CancellationToken cancellationToken = default) =>
        FacesChecked(input, distance, join, result, openings, operationName, rooms: true, cancellationToken);

    /// <summary>As the public one, without looking for a lost room where <paramref name="rooms"/> is false: of a void on the way to a wall, which is
    /// asked itself once it is made (decision 89303).</summary>
    internal static Diagnostic? FacesChecked(Shape input, double distance, JoinKind join, Shape result, IReadOnlyCollection<Face> openings, string operationName, bool rooms,
                                           CancellationToken cancellationToken)
    {
        KernelArgumentNullException.ThrowIfNull(openings);
        if (OffsetOperations.Refused(join, nameof(join)) is { } refused)
        {
            return refused;
        }
        // An expected failure on the way is the verdict, an error (decision 3008)
        return ExpectedFailures.Verdict((input, distance, join, result, openings, operationName, rooms, cancellationToken), static a =>
            // Decision 189901: a repair can close a gap by an edge's tolerance alone
            OffsetSeams.Parted(a.input, a.result, a.distance, a.operationName, a.cancellationToken) ??
            // Decision 3741: a repair can shut an opening again
            OffsetLids.Check(a.result, a.input, a.openings, a.distance, a.join, a.operationName) ??
            // Decision 75006: a repair can make a solid of one with a face turned inside out, and has no history to find it by
            OffsetLimits.TurnedOver(a.input, a.openings, a.distance, a.result, a.operationName) ??
            // Decision 87501: a repair keeps no record of whose offset a face is, so every face is asked
            (a.openings.Count == 0 ? OffsetFolds.Check(new OffsetFolds.Known(a.input, a.distance, a.openings, a.cancellationToken), OffsetOptions.Default.Tolerance, a.result, null, a.operationName) : null) ??
            OffsetOpenings.Covered(a.result, a.input, a.openings, a.distance, a.join, a.operationName) ??
            Measured(a.input, a.distance, a.join, a.result, a.openings, a.operationName, a.rooms, a.cancellationToken));

        static Diagnostic? Measured(Shape input, double distance, JoinKind join, Shape result, IReadOnlyCollection<Face> openings, string what, bool rooms, CancellationToken cancellationToken)
        {
            Diagnostic? reach = OffsetReach.Check(input, distance, join, result, openings, openings.Count > 0 ? OffsetReach.Kind.Wall : OffsetReach.Kind.Offset, what, cancellationToken, boundWall: true);
            // Decision 87904: a repair closes the gaps an engine left by widening the edges beside them
            if (reach is { IsError: true } || (reach = OffsetDepths.Check(input, openings, distance, join, result, what) ?? reach) is { IsError: true } || !rooms)
            {
                return reach;
            }
            // Decision 89303: nor does a repair put back a room. Two warnings of what couldn't be checked are said as one
            Diagnostic? lost = OffsetOperations.Lost(input, [.. openings], distance, join, [], result, openings.Count > 0, what, cancellationToken, remade: true);
            return lost is { IsError: false } && reach is not null ? reach with { Message = reach.Message + " " + lost.Message } : lost ?? reach;
        }
    }

    // The volumes of the last input and result this thread found to hold something, for Check, which comes next and needs them too. Held weakly: where
    // they are gone they are measured again
    private sealed record Volumes(Shape Input, Shape Result, double Before, double After);

    [ThreadStatic]
    private static WeakReference<Volumes>? s_holding;

    /// <summary>The error that a solid moved inwards came to nothing, or one of those it fell into (decision 89310), or null. Asked before a search for lost
    /// rooms: of faces laid on each other the side of a point takes a second to tell. <c>Check</c> asks it of what comes without that search, and doesn't
    /// measure again what is asked here.</summary>
    internal static Diagnostic? HoldsNothing(Shape input, Shape result, string what)
    {
        s_holding = null;
        if (input.AllSolids().Length == 0 || result.AllSolids().Length == 0)
        {
            return null;
        }
        try
        {
            double before = input.IntegrateVolumeOrThrow(Measured), after = result.IntegrateVolumeOrThrow(Measured);
            if (HoldsNothing(result, after, MarginOfVolume * before) is { } nothing)
            {
                return Wrong(what, nothing);
            }
            s_holding = new(new Volumes(input, result, before, after));
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ExpectedFailures.Is(e))
        {
            // Check says it
        }
        return null;
    }

    // That a solid moved inwards, or one of the several it fell into, holds no more than its own area by the length within which two points are one; null
    // where none does. Each is asked by itself, as the volume of another beside it hides it in the sum
    private static string? HoldsNothing(Shape result, double all, double margin)
    {
        var solids = result.AllSolids();
        foreach (Solid solid in solids)
        {
            Shape one = solids.Length == 1 ? result : solid;
            double volume = solids.Length == 1 ? all : one.IntegrateVolumeOrThrow(Measured);
            if (Math.Abs(volume) <= margin && volume <= Precision.Confusion() * one.IntegrateAreaOrThrow(AreaForTheBound))
            {
                return FormattableString.Invariant($"{(solids.Length == 1 ? "it" : $"one of its {solids.Length} solids")} holds nothing: its volume is {volume:G4}");
            }
        }
        return null;
    }

    private static Diagnostic? Checked(Shape input, double distance, JoinKind join, Shape result, string what, bool isWall,
                                       IReadOnlyCollection<Face>? openings)
    {
        if (input.Type != ShapeKind.Solid && input.AllSolids().Length == 0)
        {
            return null;
        }

        if (result.AllSolids().Length == 0)
        {
            return Wrong(what, FormattableString.Invariant($"from a solid it made a {result.Type}, with no solid in it"));
        }

        // From a solid with no loose faces, one beside its solids: a repair can leave part of a wall outside the solid it
        // closed, and the solid measure as if it were whole (decision 3557)
        if (LooseFaces(result) is var loose && loose > 0 && LooseFaces(input) == 0)
        {
            return Wrong(what, FormattableString.Invariant($"from a solid it made {loose} face{(loose == 1 ? "" : "s")} in no solid, beside its solid"));
        }

        BoundingBox inputBox = input.BoundsOrThrow(optimal: false), resultBox = result.BoundsOrThrow(optimal: false);
        if (inputBox.IsEmpty || resultBox.IsEmpty)
        {
            return null;
        }

        Volumes? known = s_holding is { } holding && holding.TryGetTarget(out Volumes? last) && last.Input.Equals(input) && last.Result.Equals(result) ? last : null;
        s_holding = null;
        double before = known?.Before ?? input.IntegrateVolumeOrThrow(Measured), after = known?.After ?? result.IntegrateVolumeOrThrow(Measured);
        if (!double.IsFinite(before) || before <= 0)
        {
            return null;
        }

        double margin = MarginOfVolume * before;
        if (!double.IsFinite(after) || after < -margin)
        {
            return Wrong(what, FormattableString.Invariant($"its volume is {after:G4}"));
        }

        // Nothing is left of it, or of one of its solids, and what was made is faces laid on each other (decision 89310)
        if (distance < 0 && !isWall && known is null && HoldsNothing(result, after, margin) is { } nothing)
        {
            return Wrong(what, nothing);
        }

        if (distance < 0 && after > before + margin)
        {
            return Wrong(what, FormattableString.Invariant($"moved inwards it can't hold more, and its volume is {after:G6} from {before:G6}"));
        }

        // A wall made inwards is cut from the input, so something is taken out (decision 1939)
        if (distance < 0 && isWall && after > before - margin)
        {
            return Wrong(what, FormattableString.Invariant($"hollowed inwards it must hold less, and its volume is {after:G6} from {before:G6}"));
        }

        if (distance > 0 && !isWall && after < before - margin)
        {
            return Wrong(what, FormattableString.Invariant($"moved outwards it can't hold less, and its volume is {after:G6} from {before:G6}"));
        }

        // What the offset adds or takes away, or the wall, is no more than the distance times the area bounding it
        // (decision 3557)
        if (TooMuchForItsFaces(input, distance, result, isWall, before, after, margin, what) is { } tooMuch)
        {
            return tooMuch;
        }

        // Nor less than the distance times the area of its planar faces the distance from the input (decision 3693); a wall's
        // only where its openings are known and all planar
        if ((!isWall || openings is not null && AllPlanar(openings))
            && TooLittle(input, distance, join, result, isWall, before, after, what, openings: isWall ? openings : null) is { } tooLittle)
        {
            return tooLittle;
        }

        // A wall made outwards lies outside its input, which is its cavity: a point well inside the input can't be in it
        if (distance > 0 && isWall && FillsItsCavity(input, distance, result))
        {
            return Wrong(what, "made outwards it fills the solid it was made around");
        }

        double growth = Math.Abs(distance) * (distance < 0 ? 1 : join == JoinKind.Arc ? GrowthOfArc : GrowthOfMitre);
        return Reaches(input, inputBox, result, resultBox, growth, what);
    }

    /// <summary>The error if <paramref name="result"/>, a thickening of <paramref name="input"/> (a face or shell), reaches
    /// further from it than <paramref name="reach"/>, or null: the size check of <see cref="Check(Shape, double, JoinKind, Shape, string, bool)"/>, which a face or shell,
    /// having no volume to compare, gets alone, its reach worked out from its geometry (decision 2709).</summary>
    internal static Diagnostic? ThickeningReaches(Shape input, double reach, Shape result, string what)
    {
        BoundingBox inputBox = input.BoundsOrThrow(optimal: false), resultBox = result.BoundsOrThrow(optimal: false);
        if (inputBox.IsEmpty || resultBox.IsEmpty)
        {
            return null;
        }
        return Reaches(input, inputBox, result, resultBox, reach, what);
    }

    // The error if the result's box passes the input's grown by the distance's reach, refined where the loose boxes can't tell
    private static Diagnostic? Reaches(Shape input, in BoundingBox inputBox, Shape result, in BoundingBox resultBox, double growth, string what)
    {
        double reach = LooseBox * inputBox.Minimum.DistanceTo(inputBox.Maximum) + growth;
        if (Past(inputBox, resultBox, reach))
        {
            // A loose box bounds a face by its surface's poles, which for a turned free-form face made a B-spline (its circles
            // three rational arcs, their poles a triangle about the circle) reach twice its radius out on one side: the tea
            // cup's bowl shelled 3 inwards, right, was refused so (decision 2826). The result's box is refined where that is
            // proved, each such face by its control hull split until it lies within the limit (ProvedBoxes), so it still
            // encloses the result; the input's tight box is sampled, so may fall short of the input, which can only refuse a
            // result that is right, loudly, never pass one that is wrong. With no tight box of the input, the loose refusal
            // stands
            BoundingBox tightIn = input.BoundsOrThrow(optimal: true);
            if (tightIn.IsEmpty)
            {
                return Wrong(what, string.Create(CultureInfo.InvariantCulture, $"it reaches past its input's box grown by {reach:G4}"));
            }
            double allowed = TightBox * tightIn.Minimum.DistanceTo(tightIn.Maximum) + growth;
            BoundingBox limit = tightIn.Enlarged(allowed);
            if (!ProvedBoxes.Within(ProvedBoxes.Enclosing(result, limit), limit))
            {
                return Wrong(what, string.Create(CultureInfo.InvariantCulture, $"it reaches past its input's box grown by {allowed:G4}"));
            }
        }

        return null;
    }

    /// <summary>The error if <paramref name="result"/>, a thickening of <paramref name="input"/> (a face or shell) by
    /// <paramref name="thickness"/>, holds more than the thickness times the area of its own faces, or null: the bound of
    /// decision 3557, which a thickening, having no input volume to compare, gets alone.</summary>
    internal static Diagnostic? ThickeningHolds(Shape input, double thickness, Shape result, string what)
    {
        if (result.AllSolids().Length == 0)
        {
            return null;
        }
        double held = result.IntegrateVolumeOrThrow(Measured);
        // Valid, but inside out: a cylinder cut askew came back as itself, turned (decision 88807)
        return held < 0
            ? Wrong(what, string.Create(CultureInfo.InvariantCulture, $"it is inside out, of volume {held:G6}"))
            : TooMuchForItsFaces(input, thickness, result, isWall: true, 0, held, MarginOfVolume * Math.Abs(held), what);
    }

    // The bound of decision 3557. Every point of the material an offset adds or takes away (or of a wall, or a thickening)
    // lies between the input's surface and its offset, a distance t apart along their normals, so its volume is the integral
    // over 0..t of the area of its sections parallel to the input: where the input is convex those grow towards the offset
    // side, and the offset's area bounds them; where it is concave they shrink, and the input's does; a mitre's point,
    // beyond the round level sets, is a convex piece of inradius at most t, whose volume is at most t times its surface. So
    // the volume is at most t times the area of what bounds it: the input's surface (less its openings) and the offset's,
    // and a wall's rims too, all of which are the result's faces for a wall and the input's and the result's for an offset.
    // Over the suites, a right result holds a half to a little under the whole of it; a repair that closed the wrong side, or
    // kept the input with the wall, holds many times it.
    private static Diagnostic? TooMuchForItsFaces(Shape input, double distance, Shape result, bool isWall, double before, double after,
                                                  double margin, string what)
    {
        double held = isWall ? after : Math.Abs(after - before);
        double faces = result.IntegrateAreaOrThrow(AreaForTheBound) + (isWall ? 0 : input.IntegrateAreaOrThrow(AreaForTheBound));
        double most = Math.Abs(distance) * faces * (1 + MarginOfArea) + margin;
        if (!double.IsFinite(faces) || held <= most)
        {
            return null;
        }
        return Wrong(what, FormattableString.Invariant(
            $"{(isWall ? "it holds" : distance < 0 ? "it takes away" : "it adds")} {held:G6}, more than its distance, {Math.Abs(distance):G6}, times the area of the faces bounding that, {faces:G6}, can hold ({most:G6})"));
    }

    // The areas of decision 3557's bound are wanted only to a per cent, which a right result is short of it by a half: measured
    // to 1e-3 (a joined loft's shell 68 ms where 1e-6 took 350; its area 3e-6 apart), and a per cent allowed past the bound
    private static readonly MassOptions AreaForTheBound = new() { Tolerance = 1e-3 };

    private const double MarginOfArea = 1e-2;

    /// <summary>The error if <paramref name="result"/>, a wall (<paramref name="isWall"/>, with <paramref name="openings"/>)
    /// or a whole offset of <paramref name="input"/>, holds less than its planar faces the distance from the input need, or
    /// null: decision 3693's bound, for <see cref="OffsetReach"/>, which has the openings; a whole offset's is tried in
    /// <see cref="Check(Shape, double, JoinKind, Shape, string, bool)"/>, which has its volumes.</summary>
    internal static Diagnostic? TooLittleForItsFaces(Shape input, double distance, JoinKind join, Shape result, IReadOnlyCollection<Face> openings,
                                                     bool isWall, string what)
    {
        // A wall cut at an opening that isn't planar may be cut across the segments the bound counts: not tried
        if (!isWall || join != JoinKind.Arc || result.AllSolids().Length == 0 || input.Type != ShapeKind.Solid && input.AllSolids().Length == 0)
        {
            return null;
        }
        if (!AllPlanar(openings))
        {
            return null;
        }
        return ExpectedFailures.Verdict((input, distance, join, result, what, openings), static a =>
        {
            double planar = NewPlanarArea(a.input, Math.Abs(a.distance), a.result, a.openings);
            return planar > 0
                ? TooLittle(a.input, a.distance, a.join, a.result, isWall: true, 0, a.result.IntegrateVolumeOrThrow(VolumeForTheLeast), a.what, planar)
                : null;
        });
    }

    private static bool AllPlanar(IReadOnlyCollection<Face> openings)
    {
        foreach (Face opening in openings)
        {
            if (new FaceSurfaceAdaptor(opening).GetType() != SurfaceKind.Plane)
            {
                return false;
            }
        }
        return true;
    }

    // The bound of decision 3693. With round joins a right offset is the set within t of the input's boundary (outwards
    // outside it, inwards inside), and a wall the set within t of the faces it keeps (K), cut off at each opening's
    // plane; every face either makes, but a wall's rims, lies on the level set d = t of the distance d from the input's
    // boundary (from K, for a wall: a wall's outer face lies t from the face it offsets, not from the input, a boss on a
    // plate thinner than t shows). From a point q of such a face the segment back along its normal by t ends at q's nearest
    // point of the input (of K), and d falls along it from t to 0, so it crosses none of the result's faces at d = 0 or
    // d = t; two such segments never meet but at their ends, each being the shortest way from its point (were x on both,
    // the way from one point through x to the other's foot would be as short as the shortest, so straight, so the same).
    // Where the face is planar the segments are parallel and sweep a prism of volume t times its area. For an offset that
    // prism is in what was added or taken away. For a wall, it is in the wall where it also crosses no rim: the rims lie
    // in the openings' planes, so a face is counted only where its prism, which lies in its box and that box moved by t
    // along the segments, lies on the wall's side of every opening's plane (behind the opening's outward normal); a face
    // offset from a kept face that meets an opening at an acute angle runs past the plane's trace of the kept face, and
    // its prism crosses the plane (a dovetail's sides: counted, the bound refused right walls). Curved faces count as
    // nought (a convex one's segments converge). Which faces count isn't read from their distance (a wrong result's lie
    // elsewhere): a planar face of the result is left out where it lies on a plane of an input face (a face the wall
    // keeps, a rim on a planar opening), has a vertex on an input edge (a rim, wherever it lies), or its prism may cross an
    // opening's plane; leaving one out only lowers the bound. Mitred joins are left out: a mitre's points are further than
    // t, and two mitred faces' prisms overlap along their edge.
    private static Diagnostic? TooLittle(Shape input, double distance, JoinKind join, Shape result, bool isWall, double before, double after,
                                         string what, double? planarArea = null, IReadOnlyCollection<Face>? openings = null)
    {
        if (join != JoinKind.Arc)
        {
            return null;
        }
        double t = Math.Abs(distance);
        double planar = planarArea ?? NewPlanarArea(input, t, result, openings);
        if (!(planar > 0))
        {
            return null;
        }
        double held = isWall ? after : Math.Abs(after - before);
        double least = t * planar * (1 - MarginOfLeast);
        if (!double.IsFinite(held) || held >= least)
        {
            return null;
        }
        return Wrong(what, FormattableString.Invariant(
            $"{(isWall ? "it holds" : distance < 0 ? "it takes away" : "it adds")} {held:G6}, less than its distance, {t:G6}, times the area of its planar faces that distance from its input, {planar:G6}, holds ({least:G6}, with its margin): its wall is too thin"));
    }

    // Of decision 3693's bound: a wall's volume is wanted only to a per cent or so, as its planar faces' areas are; a whole
    // offset's is the difference of two volumes, which Check has to 1e-6
    private static readonly MassOptions VolumeForTheLeast = new() { Tolerance = 1e-3 };

    // How far short of decision 3693's bound a result may fall: the areas' and volume's integration (1e-3), and faces made to
    // a tolerance; a right result with planar faces only holds the bound exactly (a slab), so it must cover them
    private const double MarginOfLeast = 2e-2;

    // The area of the planar faces of the result that lie on no plane of the input's faces and touch none of its edges
    internal static double NewPlanarArea(Shape input, double distance, Shape result, IReadOnlyCollection<Face>? openings = null)
    {
        double tolerance = Math.Max(LargestTolerance(input), LargestTolerance(result));
        double near = Math.Min(distance / 4, Math.Max(1e-7, 100 * tolerance));
        // Each opening's plane and its outward normal: a wall lies behind it
        var cuts = new List<(Point3D Origin, Vector3D Out)>();
        foreach (Face opening in openings ?? [])
        {
            if (Outward(opening) is { } normal)
            {
                cuts.Add((new FaceSurfaceAdaptor(opening).Plane().Axis.Origin, normal));
            }
        }
        var planes = new List<Axis3D>();
        foreach (Face face in input.AllFaces())
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() == SurfaceKind.Plane)
            {
                planes.Add(surface.Plane().Axis);
            }
        }
        var edges = new List<(Edge Edge, BoundingBox Box)>();
        foreach (Edge edge in input.AllEdges())
        {
            if (!global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge) && edge.BoundsOrThrow(optimal: false) is { IsEmpty: false } box)
            {
                edges.Add((edge, box.Enlarged(near)));
            }
        }
        double area = 0;
        // Each face once, though solids share it, and only a face that bounds: an internal face sweeps nothing
        var counted = new HashSet<Shape>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        foreach (Face face in result.AllFaces())
        {
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || !counted.Add(face))
            {
                continue;
            }
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Plane)
            {
                continue;
            }
            Axis3D plane = surface.Plane().Axis;
            if (OnAPlane(plane, planes, near) || Touches(face, edges, near) || cuts.Count > 0 && MayCross(face, distance, cuts, near))
            {
                continue;
            }
            area += face.IntegrateAreaOrThrow(AreaForTheBound);
        }
        return area;

        // Whether the face's prism, swept back into the wall by the distance (against its outward normal), may reach past
        // an opening's plane: measured in each opening's frame, along its normal, where a planar face reaches furthest on
        // its edges (a linear function on a plane region is greatest on its boundary), and the prism no further than the
        // face or the face moved. An edge whose reach isn't bounded leaves the face out, which only lowers the bound
        static bool MayCross(Face face, double distance, List<(Point3D Origin, Vector3D Out)> cuts, double near)
        {
            if (Outward(face) is not { } normal)
            {
                return true;
            }
            foreach (var (origin, outward) in cuts)
            {
                if (Reach(face, outward) is not { } reach)
                {
                    return true;
                }
                double furthest = reach - outward.Dot(new Vector3D(origin.X, origin.Y, origin.Z)) + Math.Max(0, -distance * normal.Dot(outward));
                if (furthest > near)
                {
                    return true;
                }
            }
            return false;
        }

        // At least how far a face reaches along a unit direction (the greatest dot product of its points with it), from its
        // edges: a line's ends, a circle's or ellipse's whole curve, a B-spline's or Bézier's poles (its hull, its weights
        // positive), each grown by the edge's tolerance; null for any other edge
        static double? Reach(Face face, Vector3D along)
        {
            double most = double.NegativeInfinity;
            foreach (Edge edge in face.AllEdges())
            {
                if (global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge))
                {
                    continue;
                }
                double grown = global::Kerf.Engine.Topology.Brep.Tool.Tolerance(edge), edgeMost;
                var curve = new EdgeCurveAdaptor(edge);
                switch (curve.GetType())
                {
                    case CurveKind.Line:
                        edgeMost = double.NegativeInfinity;
                        foreach (Vertex vertex in edge.AllVertices())
                        {
                            Point3D p = vertex.Point;
                            edgeMost = Math.Max(edgeMost, along.Dot(new Vector3D(p.X, p.Y, p.Z)) + global::Kerf.Engine.Topology.Brep.Tool.Tolerance(vertex));
                        }
                        if (double.IsNegativeInfinity(edgeMost))
                        {
                            return null;
                        }
                        break;
                    case CurveKind.Circle:
                    {
                        Circle3D circle = curve.Circle();
                        Point3D c = circle.Axis.Origin;
                        double tilt = along.Dot(new Vector3D(circle.Axis.Direction));
                        edgeMost = along.Dot(new Vector3D(c.X, c.Y, c.Z)) + circle.Radius * Math.Sqrt(Math.Max(0, 1 - tilt * tilt));
                        break;
                    }
                    case CurveKind.Ellipse:
                    {
                        Ellipse3D ellipse = curve.Ellipse();
                        Point3D c = ellipse.Origin;
                        edgeMost = along.Dot(new Vector3D(c.X, c.Y, c.Z)) + ellipse.MajorRadius;
                        break;
                    }
                    case CurveKind.BSplineCurve or CurveKind.BezierCurve:
                    {
                        IReadOnlyList<Point3D> poles;
                        IReadOnlyList<double> weights;
                        if (curve.GetType() == CurveKind.BSplineCurve)
                        {
                            var spline = curve.BSpline();
                            (poles, weights) = (spline.ControlPoints, spline.IsRational ? spline.Weights : []);
                        }
                        else
                        {
                            var bezier = curve.Bezier();
                            (poles, weights) = (bezier.ControlPoints, bezier.IsRational ? bezier.Weights : []);
                        }
                        edgeMost = double.NegativeInfinity;
                        for (int k = 0; k < poles.Count; k++)
                        {
                            if (weights.Count > 0 && !(weights[k] > 0))
                            {
                                return null;
                            }
                            edgeMost = Math.Max(edgeMost, along.Dot(new Vector3D(poles[k].X, poles[k].Y, poles[k].Z)));
                        }
                        break;
                    }
                    default:
                        return null;
                }
                if (!double.IsFinite(edgeMost))
                {
                    return null;
                }
                most = Math.Max(most, edgeMost + grown);
            }
            return double.IsFinite(most) ? most : null;
        }

        static bool OnAPlane(in Axis3D plane, List<Axis3D> planes, double near)
        {
            Vector3D normal = new(plane.Direction);
            foreach (Axis3D other in planes)
            {
                Vector3D n = new(other.Direction);
                if (Math.Abs(normal.Dot(n)) >= 1 - 1e-6 && Math.Abs(n.Dot(new Vector3D(other.Origin, plane.Origin))) <= near)
                {
                    return true;
                }
            }
            return false;
        }

        static bool Touches(Face face, List<(Edge Edge, BoundingBox Box)> edges, double near)
        {
            foreach (Vertex vertex in face.AllVertices())
            {
                Point3D p = vertex.Point;
                foreach (var (edge, box) in edges)
                {
                    if (!box.Contains(p))
                    {
                        continue;
                    }
                    var extrema = new global::Kerf.Engine.Measurement.Distance.ExtPC(vertex, edge);
                    if (!extrema.IsDone)
                    {
                        // Unknown: counted as touching, which only lowers the bound
                        return true;
                    }
                    for (int n = 1; n <= extrema.ExtCount; n++)
                    {
                        if (Math.Sqrt(extrema.SquareDistance(n)) <= near)
                        {
                            return true;
                        }
                    }
                    extrema.TrimmedSquareDistances(out double first, out double last, out _, out _);
                    if (Math.Sqrt(Math.Min(first, last)) <= near)
                    {
                        return true;
                    }
                }
            }
            return false;
        }
    }

    // A planar face's unit normal out of its solid (its surface's, turned where the face is reversed), or null
    private static Vector3D? Outward(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return null;
        }
        global::Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        double u = double.IsFinite(u0) && double.IsFinite(u1) ? (u0 + u1) / 2 : 0, v = double.IsFinite(v0) && double.IsFinite(v1) ? (v0 + v1) / 2 : 0;
        surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D n = du.Cross(dv);
        double length = n.Magnitude;
        if (!(length > 1e-300))
        {
            return null;
        }
        return n * ((face.Orientation == Orientation.Reversed ? -1 : 1) / length);
    }

    // The largest tolerance of a shape's faces, edges and vertices
    private static double LargestTolerance(Shape shape)
    {
        double most = 0;
        foreach (Face face in shape.AllFaces())
        {
            most = Math.Max(most, global::Kerf.Engine.Topology.Brep.Tool.Tolerance(face));
        }
        foreach (Edge edge in shape.AllEdges())
        {
            most = Math.Max(most, global::Kerf.Engine.Topology.Brep.Tool.Tolerance(edge));
        }
        foreach (Vertex vertex in shape.AllVertices())
        {
            most = Math.Max(most, global::Kerf.Engine.Topology.Brep.Tool.Tolerance(vertex));
        }
        return most;
    }

    // The faces of a shape in none of its solids
    private static int LooseFaces(Shape shape)
    {
        var inSolids = new HashSet<Shape>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        foreach (Shape solid in shape.AllSolids())
        {
            foreach (Shape face in solid.AllFaces())
            {
                inSolids.Add(face);
            }
        }
        int loose = 0;
        foreach (Shape face in shape.AllFaces())
        {
            if (!inSolids.Contains(face))
            {
                loose++;
            }
        }
        return loose;
    }

    // Past the input's tight box, this much of its diagonal is allowed, as a tight box is near its shape
    private const double TightBox = 0.01;

    private static bool Past(in BoundingBox input, in BoundingBox result, double reach) =>
        result.Minimum.X < input.Minimum.X - reach || result.Minimum.Y < input.Minimum.Y - reach || result.Minimum.Z < input.Minimum.Z - reach
        || result.Maximum.X > input.Maximum.X + reach || result.Maximum.Y > input.Maximum.Y + reach || result.Maximum.Z > input.Maximum.Z + reach;

    // The input's centre of mass, if it's inside the input by more than half the distance, inside the wall too: a proof the wall is
    // wrong. A centre that isn't well inside (a ring's) proves nothing.
    private static bool FillsItsCavity(Shape input, double distance, Shape wall)
    {
        Point3D centre = input.MassProperties(Dimension.Volume, Measured).CenterOfMass;
        double depth = distance / 2;
        // A point that can't be decided fails the offset with its code (decision 2941), never reads as no proof
        return global::Kerf.Engine.Classification.KeptClassifiers.Decided(input, centre, depth) == Containment.In && global::Kerf.Engine.Classification.KeptClassifiers.Decided(wall, centre, depth) == Containment.In;
    }

    private static Diagnostic Wrong(string what, string why) => Diagnostic.Error(DiagnosticCode.InvalidResult, $"{what} is wrong: {why}.");
}
