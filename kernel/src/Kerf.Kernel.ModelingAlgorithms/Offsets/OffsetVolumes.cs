// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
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
/// point of a mitre: an apex of half-angle 0.1 degrees moves 573 times the distance. There's no rule for what isn't a solid.
/// Public, as <c>BooleanVolumes</c> is, for <c>Kerf.Modeling</c>, on the public API alone, which repairs an invalid offset and
/// then checks what the repair made.
/// </remarks>
public static class OffsetVolumes
{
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
    /// join no offset builds (<see cref="JoinKind.Tangent"/>).</summary>
    /// <param name="input">The shape.</param>
    /// <param name="distance">How far: outwards when positive.</param>
    /// <param name="join">The join, which says how far a corner can go.</param>
    /// <param name="result">What came of it.</param>
    /// <param name="operationName">What to call it.</param>
    /// <param name="isWall">A hollow solid: it holds less than a whole offset, so outwards there is no lower limit; inwards it must hold less than its input.</param>
    public static Diagnostic? Check(Shape input, double distance, JoinKind join, Shape result, string operationName, bool isWall = false)
    {
        if (OffsetOperations.Refused(join, nameof(join)) is { } refused)
        {
            return refused;
        }
        // A volume or center it needs that couldn't be confirmed, a point it needs that the classifier couldn't decide (decision
        // 2941), or a fit kept past its tolerance where nothing watches (decision 3008): it can't vouch for the result, so that
        // is its verdict
        return ExpectedFailures.Verdict((input, distance, join, result, operationName, isWall),
            static a => Checked(a.input, a.distance, a.join, a.result, a.operationName, a.isWall));
    }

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
    /// <para><b>What it can't see.</b> Only those points are tried, so a pass is no proof: a feature smaller than the spacing of
    /// the grid, a face whose grid points all fall outside it, a point whose side is uncertain (a ray through an edge or
    /// tangent to a face), material missing near a freeform face or within the distance of a face, and material kept further
    /// than the distance outside an offset outwards all pass. A wall made outwards isn't tried within the distance of an
    /// opening, where it ends.</para>
    /// <para><b>Where nothing is tried</b> it says so, with <c>offset.unverified</c>: the input has no solid, the result has
    /// none, the distance is no more than about 120 times the faces' largest tolerance (the edges' don't count: a repair can
    /// make them large), or no point of any face could be tried.</para>
    /// <para><b>The skin only.</b> The rules are those of the skin offset, a side of the shape, which is the only offset Kerf
    /// builds (OCCT's has no other): a result made another way, such as a pipe round an open shape or both sides of it, isn't
    /// what they judge.</para>
    /// <para>Public, as <see cref="Check"/> is, for Kerf.Modeling, which repairs an invalid offset and must check the repair.</para>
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
                                         CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(openings);
        if (OffsetOperations.Refused(join, nameof(join)) is { } refused)
        {
            return refused;
        }
        // An expected failure on the way is the verdict, an error (decision 3008)
        return ExpectedFailures.Verdict((input, distance, join, result, openings, operationName, cancellationToken), static a =>
            OffsetReach.Check(a.input, a.distance, a.join, a.result, a.openings, a.openings.Count > 0 ? OffsetReach.Kind.Wall : OffsetReach.Kind.Offset,
                              a.operationName, a.cancellationToken));
    }

    private static Diagnostic? Checked(Shape input, double distance, JoinKind join, Shape result, string what, bool isWall)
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
        // closed, and the solid measure as if it were whole (decision 95801)
        if (LooseFaces(result) is var loose && loose > 0 && LooseFaces(input) == 0)
        {
            return Wrong(what, FormattableString.Invariant($"from a solid it made {loose} face{(loose == 1 ? "" : "s")} in no solid, beside its solid"));
        }

        BoundingBox inputBox = input.BoundsOrThrow(optimal: false), resultBox = result.BoundsOrThrow(optimal: false);
        if (inputBox.IsEmpty || resultBox.IsEmpty)
        {
            return null;
        }

        double before = input.IntegrateVolumeOrThrow(Measured), after = result.IntegrateVolumeOrThrow(Measured);
        if (!double.IsFinite(before) || before <= 0)
        {
            return null;
        }

        double margin = MarginOfVolume * before;
        if (!double.IsFinite(after) || after < -margin)
        {
            return Wrong(what, FormattableString.Invariant($"its volume is {after:G4}"));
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
        // (decision 95801)
        if (TooMuchForItsFaces(input, distance, result, isWall, before, after, margin, what) is { } tooMuch)
        {
            return tooMuch;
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
    /// further from it than <paramref name="reach"/>, or null: the size check of <see cref="Check"/>, which a face or shell,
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
    /// decision 95801, which a thickening, having no input volume to compare, gets alone.</summary>
    internal static Diagnostic? ThickeningHolds(Shape input, double thickness, Shape result, string what)
    {
        if (result.AllSolids().Length == 0)
        {
            return null;
        }
        double held = result.IntegrateVolumeOrThrow(Measured);
        return TooMuchForItsFaces(input, thickness, result, isWall: true, 0, held, MarginOfVolume * Math.Abs(held), what);
    }

    // The bound of decision 95801. Every point of the material an offset adds or takes away (or of a wall, or a thickening)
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

    // The areas of decision 95801's bound are wanted only to a per cent, which a right result is short of it by a half: measured
    // to 1e-3 (a joined loft's shell 68 ms where 1e-6 took 350; its area 3e-6 apart), and a per cent allowed past the bound
    private static readonly MassOptions AreaForTheBound = new() { Tolerance = 1e-3 };

    private const double MarginOfArea = 1e-2;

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
