// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Construction;

public sealed partial class LocalFrame
{
    /// <summary>How many times its size a shape's furthest coordinate may be before it is moved to the origin to be worked on.</summary>
    internal const double FarFactor = 1024;

    // The same for an operation that has failed where the shape is, tried again near the origin (decision 95852)
    private const double FarOnceFailed = 64;

    private static readonly AsyncLocal<bool> Retrying = new();

    /// <summary>The translation that brings <paramref name="shape"/> near the origin, or null where it is near already (or
    /// has no bounds).</summary>
    internal static Vector3D? Shift(Shape shape) => Shift(shape, FarFactor);

    private static Vector3D? Shift(Shape shape, double factor)
    {
        BoundingBox box;
        try
        {
            box = shape.BoundsOrThrow(optimal: false);
        }
        catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
        {
            return null;
        }
        return ShiftOf(box, factor);
    }

    /// <summary>
    /// <paramref name="here"/>, and where that fails on a shape more than <see cref="FarOnceFailed"/> times its size from the origin, <paramref name="near"/>
    /// with the shift that brings it there, where that succeeds (decision 95852). Short of <see cref="FarFactor"/> an operation works where the shape is, as
    /// its results there are good, but what depends on two things meeting exactly, as a round that uses a face up, can be lost to the coordinates' last
    /// digits. Asked once: an operation run on the way to another's result isn't tried again itself.
    /// </summary>
    internal static Result<ShapeWithHistory<Shape>> OrNear(Shape shape, Func<Result<ShapeWithHistory<Shape>>> here, Func<Vector3D, Result<ShapeWithHistory<Shape>>> near,
                                                          DiagnosticCode final)
    {
        if (Retrying.Value || Shift(shape, FarOnceFailed) is not { } shift)
        {
            return here();
        }
        // Watched, as what was fitted loosely is this result's to warn of, and has no scope round it here (decision 2797)
        return InexactFits.Watched(() => Tried(shift));

        Result<ShapeWithHistory<Shape>> Tried(Vector3D shift)
        {
            Retrying.Value = true;
            try
            {
                (Result<ShapeWithHistory<Shape>> made, Fits? fits) = Isolated(here);
                if (!made.IsSuccess && !made.Diagnostics.Any(d => d.Code == final))
                {
                    (Result<ShapeWithHistory<Shape>> there, Fits? its) = Isolated(() => near(shift));
                    if (there.IsSuccess)
                    {
                        (made, fits) = (there, its);
                    }
                }
                fits?.Report();
                return made;
            }
            finally
            {
                Retrying.Value = false;
            }
        }
    }

    /// <summary>As <see cref="Shift(Shape)"/>, by <paramref name="known"/>, the shape's box, where it is finite, and by its loose box
    /// where it isn't.</summary>
    internal static Vector3D? ShiftOf(in ShapeBox known, Shape shape) =>
        known.TryGetBox(out BoundingBox box) ? ShiftOf(box) : Shift(shape);

    /// <summary>Whether <paramref name="distance"/> is far for a shape of this size: more than <see cref="FarFactor"/> times it.</summary>
    internal static bool IsFar(Shape shape, double distance)
    {
        try
        {
            BoundingBox box = shape.BoundsOrThrow(optimal: false);
            return !box.IsEmpty && distance > FarFactor * box.Minimum.DistanceTo(box.Maximum);
        }
        catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
        {
            return false;
        }
    }

    private static Vector3D? ShiftOf(in BoundingBox box, double factor = FarFactor)
    {
        if (box.IsEmpty)
        {
            return null;
        }
        Point3D lo = box.Minimum, hi = box.Maximum;
        double reach = Reach(box);
        double size = lo.DistanceTo(hi);
        if (!double.IsFinite(reach) || !(size > 0) || !(reach > factor * size))
        {
            return null;
        }
        // A power of two at least the size: the centre rounded to it is a few bits, which subtract and add back exactly
        double grid = Math.Pow(2, Math.Ceiling(Math.Log2(size)));
        static double Rounded(double c, double g) => Math.Round(c / g) * g;
        var centre = new Vector3D(Rounded(0.5 * (lo.X + hi.X), grid), Rounded(0.5 * (lo.Y + hi.Y), grid), Rounded(0.5 * (lo.Z + hi.Z), grid));
        return centre * -1;
    }

    // The frame that copies, for shapes drawn far off (decision 3602): an operation run on a copy of its input moved near the origin, its result moved back. The
    // algorithms' tolerances are absolute (OCCT's 1e-7 above all), and the coordinates far from the origin are rounded to
    // about 2.2e-16 of their size: 1e8 away that is 2.2e-8, a fifth of 1e-7, and a fillet of radius 0.5 failed there that
    // built at the origin. Near the origin the input is used as it is; further than FarFactor times its size
    // it is translated by a vector rounded to a power of two no smaller than its size. A coordinate within a factor of two
    // of the vector's (every coordinate of the part in an axis where it is far from the origin) differs from it exactly
    // (Sterbenz's lemma), and adding the vector back restores what the operation left as it was bit for bit. Not every
    // coordinate is: one nearer zero in an axis whose shift isn't zero (a part straddling a coordinate plane in that axis,
    // far in another) and an analytic surface's or curve's placement far from the part (a plane's origin anywhere on it) are
    // rounded, there and back, by up to an ulp of the shift, the rounding the coordinates there have anyway (a translation
    // adds to points only: weights, knots, directions and parameters unchanged). Where the copy's operation fails for a
    // reason of accuracy and the shape's own succeeds, the shape's own is taken; a result valid near the origin is checked
    // again where the shape is.
    // The history runs from the given shape's sub-shapes to the result's; the diagnostics name the given shape's sub-shapes
    // and the result's, and their messages, written where the operation ran, say that their coordinates are relative to the
    // translation (lengths, radii and tolerances are the same in both places).
    /// <summary>
    /// <paramref name="operation"/> run on <paramref name="input"/> moved by <paramref name="shift"/>, given a map from the
    /// input's sub-shapes to the copy's, and its result moved back; <paramref name="inPlace"/> (the operation where the
    /// input is, not moved again) where the copy can't be made or a shape handed to the operation has no copy, where the
    /// copy's fails for a reason of accuracy (<paramref name="accuracyFailure"/>) and that succeeds, or where the result
    /// moved back isn't valid and that is. With <paramref name="check"/> the result moved back is checked again: moving
    /// rounds every coordinate to the grid where the shape is, and a result valid near the origin can be past its stored
    /// tolerances there. Where <paramref name="unplaced"/> is given, which takes a shape's placements into its geometry, the copy
    /// of a shape that has any is made so (<see cref="Unlocated"/>).
    /// </summary>
    internal static Result<ShapeWithHistory<Shape>> Run(Shape input, Vector3D shift,
                                                       Func<Shape, Func<Shape, Shape>, Result<ShapeWithHistory<Shape>>> operation,
                                                       Func<Result<ShapeWithHistory<Shape>>> inPlace,
                                                       Func<Diagnostic, bool> accuracyFailure, bool check, Func<Shape, Shape?>? unplaced = null)
    {
        Shape near = input;
        Dictionary<Shape, Shape>? copyOf = unplaced is not null ? Unlocated(input, shift, unplaced, out near) : null;
        if (copyOf is null)
        {
            if (!input.Transformed(Transform3D.Translation(shift), copyGeometry: true).TryGetValue(out ShapeWithHistory<Shape>? there))
            {
                return inPlace();
            }
            copyOf = Copies(input, there);
            near = there.Shape;
        }
        var givenOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (var (given, copy) in copyOf)
        {
            givenOf[copy] = given;
        }
        // Every shape handed to the operation must have its copy: one left where it is (a wire, before 3602 was reviewed,
        // as the copy's history names no wires) would be worked on far away, and the result moved back as far again
        Shape ToCopy(Shape given) =>
            copyOf.TryGetValue(given, out Shape copy) ? copy.Oriented(given.Orientation) : throw new UnmappedException();

        // The copy's fits kept past their tolerance are recorded on their own, and said only if the copy's result is the one
        // given: a copy that failed, its place taken by the run in place, leaves no warning of its own in that result
        Result<ShapeWithHistory<Shape>> made;
        Fits? fits;
        try
        {
            (made, fits) = Isolated(() => operation(near, ToCopy));
        }
        catch (UnmappedException)
        {
            return inPlace();
        }

        // The operation where the shape is, its fits said only if its result is the one taken
        Result<ShapeWithHistory<Shape>>? InPlaceTaken()
        {
            var (here, hereFits) = Isolated(inPlace);
            if (!here.IsSuccess)
            {
                return null;
            }
            hereFits?.Report();
            return here;
        }

        if (!made.IsSuccess && made.Error is { } error && accuracyFailure(error) && InPlaceTaken() is { } inPlaceResult)
        {
            // Where the copy fails for a reason of accuracy and the shape itself doesn't, the shape's result is taken: moving
            // it never loses a result. A refusal of principle (a radius too large for the faces) is the copy's answer
            return inPlaceResult;
        }
        var back = new Vector3D(-shift.X, -shift.Y, -shift.Z);
        string note = string.Create(CultureInfo.InvariantCulture,
            $" (It was worked out with the shape moved by ({shift.X:G17}, {shift.Y:G17}, {shift.Z:G17}), near the origin, where its coordinates keep their digits: a point in this message is in that place; add ({back.X:G17}, {back.Y:G17}, {back.Z:G17}) for the shape's own.)");

        // The result moved back, with what each of its sub-shapes became
        var resultOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        Diagnostic? raised = null;
        Diagnostic? stillInvalid = null;
        ShapeWithHistory<Shape>? Back(ShapeWithHistory<Shape> local, bool checkIt)
        {
            if (!local.Shape.Transformed(Transform3D.Translation(back), copyGeometry: true).TryGetValue(out ShapeWithHistory<Shape>? home))
            {
                return null;
            }
            foreach (Shape sub in SubShapes(local.Shape))
            {
                if (home.History.Modified(sub) is [Shape moved])
                {
                    resultOf[sub] = moved;
                }
            }
            Shape result = home.Shape;
            if (checkIt && Validity.Problem(result, "The result moved back") is { } problem)
            {
                // Valid near the origin, not where the shape is: the coordinates' rounding there (50 times the double precision
                // of the largest) is past tolerances the result stored near the origin. Raised to it, and said, if that
                // makes it valid; else the result isn't valid, which is said
                double floor = RoundingFloor(result);
                Shape limited = new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().ToleranceLimited(result, floor, out bool changed);
                if (changed && Paired(result, limited) is { } pairs && Validity.Problem(limited, "The result moved back") is null)
                {
                    foreach (Shape key in resultOf.Keys.ToList())
                    {
                        if (pairs.TryGetValue(resultOf[key], out Shape now))
                        {
                            resultOf[key] = now.Oriented(resultOf[key].Orientation);
                        }
                    }
                    result = limited;
                    raised = Diagnostic.Warning(ConstructionDiagnostics.ToleranceGrown, string.Create(CultureInfo.InvariantCulture,
                        $"The result was worked out near the origin and moved back, where its coordinates are rounded to the grid of their size: its tolerances below {floor:G3} (50 times the double precision of its largest coordinate, {floor / (50 * DoubleEpsilon):G3}) were raised to it, without which it wasn't valid there ({problem.Message})."))
                        .WithValue("tolerance", floor);
                }
                else
                {
                    stillInvalid = problem;
                }
            }
            return new ShapeWithHistory<Shape>(result, Carried(local.History));
        }

        // What the operation says of each copy, said of the given sub-shape it copies, its images moved back. Written out
        // rather than composed (ShapeHistory.Then), which lost what a copy generated: a fillet's faces from its edges. A
        // copy the operation says nothing of is in the result as it was where it is a sub-shape of it
        ShapeHistory Carried(ShapeHistory history)
        {
            var entries = new List<ShapeHistoryEntry>();
            ImmutableArray<Shape> Moved(IEnumerable<Shape> images) =>
                [.. images.Select(i => resultOf.TryGetValue(i, out Shape m) ? m.Oriented(i.Orientation) : i)];
            foreach (var (given, copy) in copyOf)
            {
                IReadOnlyList<Shape> modified = history.Modified(copy);
                if (modified.Count > 0)
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Modified, Moved(modified)));
                }
                else if (resultOf.TryGetValue(copy, out Shape kept))
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Modified, [kept]));
                }
                IReadOnlyList<Shape> generated = history.Generated(copy);
                if (generated.Count > 0)
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Generated, Moved(generated)));
                }
                if (history.IsRemoved(copy))
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Removed, []));
                }
            }
            return ShapeHistory.Create(entries);
        }

        ShapeWithHistory<Shape>? built = made.TryGetValue(out ShapeWithHistory<Shape>? value) ? Back(value, check)
            : made.TryGetInvalid(out ShapeWithHistory<Shape>? invalid) ? Back(invalid, false) : null;
        if ((made.IsSuccess || made.TryGetInvalid(out _)) && built is null)
        {
            // Not moved back: what was made can't be given, which is said, never the copy in the wrong place
            return Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(ConstructionDiagnostics.TransformFailed,
                "The result, worked out near the origin, couldn't be moved back to where the shape is."));
        }
        if (stillInvalid is not null && InPlaceTaken() is { } validHere)
        {
            // Not valid where the shape is, even with its tolerances raised to the coordinates' rounding: the operation where
            // the shape is, where it succeeds (its own checks passed)
            return validHere;
        }
        if (fits is { } fit && made.IsSuccess)
        {
            // The worst of the copy's fits, said as the copy's work would have said it
            fit.Report();
        }

        // Shapes the diagnostics name: the given shape's where they are copies of it, the result's where they are of the
        // copy's result. A shape the operation made on the way and didn't keep (a tool, a trial face) is in neither, and is
        // named as it was made, near the origin, as the note in the message says
        Shape Home(Shape s) =>
            givenOf.TryGetValue(s, out Shape given) ? given.Oriented(s.Orientation)
            : resultOf.TryGetValue(s, out Shape moved) ? moved.Oriented(s.Orientation)
            : s;
        ImmutableArray<Diagnostic> diagnostics = [.. made.Diagnostics.Select(d =>
            (d.Shapes.IsEmpty ? d : d.WithShapes(d.Shapes.Select(Home))) with { Message = d.Message + note })];
        if (raised is not null)
        {
            diagnostics = diagnostics.Add(raised);
        }
        if (made.IsSuccess && stillInvalid is null)
        {
            return Result<ShapeWithHistory<Shape>>.Success(built!, diagnostics);
        }
        if (made.IsSuccess)
        {
            // Valid near the origin, not where the shape is, and the operation where it is failed: given, but as not valid
            return Result<ShapeWithHistory<Shape>>.Invalid(built!, stillInvalid! with
            {
                Message = stillInvalid!.Message + " (It was valid worked out near the origin; moved back to where the shape is, its coordinates rounded to the grid of their size, it isn't, even with its tolerances raised to that rounding.)",
            }, diagnostics);
        }
        return built is not null
            ? Result<ShapeWithHistory<Shape>>.Invalid(built, diagnostics)
            : Result<ShapeWithHistory<Shape>>.Failure(diagnostics);
    }

    /// <summary>
    /// The copy near the origin of a shape that has placements in it, and the input's sub-shapes with their copies; null where
    /// it has none, or the copy can't be made or proved (the caller then copies as before). A shape moved far away the usual
    /// way keeps its geometry where it was made, under a placement: the copy by transformation moves that geometry by the
    /// shift and leaves the placement, so that the geometry is as far off the other way and every point of it, read through
    /// the placement, is rounded as it was far away. Near the origin in name only: a varying fillet 1e6 away was refused as
    /// off its round (lane VRF, review 2). Here the shift goes into the placements first, where a move far and a move back
    /// cancel exactly, and the placements are then taken into the geometry (<paramref name="unplaced"/>, the caller's, as healing isn't Core's to use).
    /// </summary>
    private static Dictionary<Shape, Shape>? Unlocated(Shape input, Vector3D shift, Func<Shape, Shape?> unplaced, out Shape near)
    {
        near = input;
        if (SubShapes(input).All(static s => s.Placement.IsIdentity))
        {
            return null;
        }
        Shape there;
        try
        {
            if (unplaced(input.Moved(Transform3D.Translation(shift))) is not { } taken)
            {
                return null;
            }
            there = taken;
        }
        catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
        {
            return null;
        }
        if (SubShapes(there).Any(static s => !s.Placement.IsIdentity))
        {
            return null;
        }
        // Paired in the order an explorer meets them, each pair proved: a vertex by where it is, the others by their children
        var copyOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        bool Proved(Shape given, Shape copy)
        {
            if (given.Type != copy.Type || given.Orientation != copy.Orientation)
            {
                return false;
            }
            if (given.Type == ShapeKind.Vertex)
            {
                Point3D a = Kerf.Engine.Topology.Brep.Tool.Pnt(ShapeCasts.Vertex(given)), b = Kerf.Engine.Topology.Brep.Tool.Pnt(ShapeCasts.Vertex(copy));
                double reach = Math.Max(Math.Abs(a.X), Math.Max(Math.Abs(a.Y), Math.Abs(a.Z)));
                return a.Translated(shift).DistanceTo(b) <= Kerf.Engine.Topology.Brep.Tool.Tolerance(ShapeCasts.Vertex(given)) + 64 * DoubleEpsilon * reach;
            }
            var x = new Iterator(given);
            var y = new Iterator(copy);
            for (; x.More() && y.More(); x.Next(), y.Next())
            {
                if (!copyOf.TryGetValue(x.Value(), out Shape mapped) || !mapped.IsSame(y.Value()) || x.Value().Orientation != y.Value().Orientation)
                {
                    return false;
                }
            }
            return !x.More() && !y.More();
        }
        foreach (ShapeKind kind in Kinds.Reverse())
        {
            List<Shape> given = OfKind(input, kind), copies = OfKind(there, kind);
            if (given.Count != copies.Count)
            {
                return null;
            }
            for (int i = 0; i < given.Count; i++)
            {
                if (!Proved(given[i], copies[i]))
                {
                    return null;
                }
                copyOf[given[i]] = copies[i];
            }
        }
        // Compounds are none of the kinds above, and an explorer doesn't look for one inside another: they are paired from
        // the given shape down, child by child, each child a compound paired the same way or a shape proved above. Two
        // instances of a part in a compound are a compound in a compound, which had no copy, so that the whole had none
        // and was copied as before: a law on one of two instances 1e6 away was refused as off its round (review 3)
        bool Nested(Shape given, Shape copy)
        {
            if (given.Type != ShapeKind.Compound)
            {
                return Proved(given, copy);
            }
            if (copy.Type != ShapeKind.Compound || given.Orientation != copy.Orientation)
            {
                return false;
            }
            var x = new Iterator(given);
            var y = new Iterator(copy);
            for (; x.More() && y.More(); x.Next(), y.Next())
            {
                if (copyOf.TryGetValue(x.Value(), out Shape mapped))
                {
                    if (!mapped.IsSame(y.Value()) || x.Value().Orientation != y.Value().Orientation)
                    {
                        return false;
                    }
                }
                else if (x.Value().Type != ShapeKind.Compound || !Nested(x.Value(), y.Value()))
                {
                    return false;
                }
            }
            if (x.More() || y.More())
            {
                return false;
            }
            copyOf[given] = copy;
            return true;
        }
        if (!copyOf.ContainsKey(input))
        {
            if (!Nested(input, there))
            {
                return null;
            }
            copyOf[input] = there;
        }
        near = there;
        return copyOf;
    }

    /// <summary>
    /// Whether <paramref name="error"/> is a failure of accuracy, where the operation run where the shape is may do better
    /// than the copy's (decision 3602, as reviewed): the result not valid, not converged, an engine fault, a fit past its
    /// tolerance, or one of the operation's own <paramref name="own"/>. Refusals of principle (a radius too large, a work
    /// limit, a cancellation) are not.
    /// </summary>
    internal static bool AccuracyFailure(Diagnostic error, params ReadOnlySpan<DiagnosticCode> own)
    {
        if (error.Code == DiagnosticCode.InvalidResult || error.Code == DiagnosticCode.NotConverged
            || error.Code == DiagnosticCode.EngineFault || error.Code == GeometryDiagnostics.ConversionInexact)
        {
            return true;
        }
        foreach (DiagnosticCode code in own)
        {
            if (error.Code == code)
            {
                return true;
            }
        }
        return false;
    }

    private const double DoubleEpsilon = 2.220446049250313e-16;

    // The owner's numeric floor where a shape is: 50 times the double precision of the largest coordinate its box reaches
    private static double RoundingFloor(Shape shape)
    {
        BoundingBox box = shape.BoundsOrThrow(optimal: false);
        return 50 * DoubleEpsilon * Reach(box);
    }

    // The worst fit an isolated attempt recorded, to be said if its result is taken
    private readonly record struct Fits(double Largest, double Tolerance, string What)
    {
        public void Report() => InexactFits.Report(Largest, Tolerance, What);
    }

    private static (Result<ShapeWithHistory<Shape>> Made, Fits? Fits) Isolated(Func<Result<ShapeWithHistory<Shape>>> work)
    {
        if (!InexactFits.IsWatched)
        {
            return (work(), null);
        }
        using InexactFits.Scope attempt = InexactFits.WatchIsolated();
        Result<ShapeWithHistory<Shape>> made = work();
        return (made, attempt.Recorded.Count > 0 ? new Fits(attempt.Recorded.Largest, attempt.Recorded.Tolerance, attempt.Recorded.What) : null);
    }

    // Thrown by the map to the copy for a shape it has no copy of; caught in Run, which then works in place
    private sealed class UnmappedException : Exception
    {
    }

    /// <summary>
    /// The input's sub-shapes (and itself) and their copies. Vertices, edges, faces and solids by the copy's history; the
    /// history names no wires, shells, composite solids or compounds (<c>BRepTools_History</c> supports only the four), so
    /// those are paired in the order an explorer meets them, each pair proved by its children: the copies of a wire's edges
    /// in order are the copy's edges, with their orientations. One that can't be proved is left out (no copy).
    /// </summary>
    internal static Dictionary<Shape, Shape> Copies(Shape input, ShapeWithHistory<Shape> there)
    {
        var copyOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (Shape sub in SubShapes(input))
        {
            if (there.History.Modified(sub) is [Shape copy])
            {
                copyOf[sub] = copy;
            }
        }
        bool Proved(Shape given, Shape copy)
        {
            if (given.Type != copy.Type || given.Orientation != copy.Orientation)
            {
                return false;
            }
            var a = new Iterator(given);
            var b = new Iterator(copy);
            for (; a.More() && b.More(); a.Next(), b.Next())
            {
                if (!copyOf.TryGetValue(a.Value(), out Shape mapped) || !mapped.IsSame(b.Value())
                    || a.Value().Orientation != b.Value().Orientation)
                {
                    return false;
                }
            }
            return !a.More() && !b.More();
        }
        foreach (ShapeKind kind in (ReadOnlySpan<ShapeKind>)[ShapeKind.Wire, ShapeKind.Shell, ShapeKind.Solid, ShapeKind.CompositeSolid])
        {
            List<Shape> given = OfKind(input, kind), copies = OfKind(there.Shape, kind);
            if (given.Count != copies.Count)
            {
                continue;
            }
            for (int i = 0; i < given.Count; i++)
            {
                if (!copyOf.ContainsKey(given[i]) && Proved(given[i], copies[i]))
                {
                    copyOf[given[i]] = copies[i];
                }
            }
        }
        if (!copyOf.ContainsKey(input) && Proved(input, there.Shape))
        {
            copyOf[input] = there.Shape;
        }
        return copyOf;
    }

    // Pairs of the sub-shapes of two shapes of the same structure (one with its tolerances raised), in explorer order; null
    // where their counts differ
    private static Dictionary<Shape, Shape>? Paired(Shape a, Shape b)
    {
        var pairs = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (ShapeKind kind in Kinds)
        {
            List<Shape> x = OfKind(a, kind), y = OfKind(b, kind);
            if (x.Count != y.Count)
            {
                return null;
            }
            for (int i = 0; i < x.Count; i++)
            {
                pairs[x[i]] = y[i];
            }
        }
        pairs[a] = b;
        return pairs;
    }

    private static List<Shape> OfKind(Shape shape, ShapeKind kind)
    {
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        var found = new List<Shape>();
        for (var explorer = new Explorer(shape, kind); explorer.More(); explorer.Next())
        {
            if (seen.Add(explorer.Current()))
            {
                found.Add(explorer.Current());
            }
        }
        return found;
    }

    private static readonly ImmutableArray<ShapeKind> Kinds =
        [ShapeKind.CompositeSolid, ShapeKind.Solid, ShapeKind.Shell, ShapeKind.Face, ShapeKind.Wire, ShapeKind.Edge, ShapeKind.Vertex];

    internal static IEnumerable<Shape> SubShapes(Shape shape)
    {
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (ShapeKind kind in Kinds)
        {
            for (var explorer = new Explorer(shape, kind); explorer.More(); explorer.Next())
            {
                if (seen.Add(explorer.Current()))
                {
                    yield return explorer.Current();
                }
            }
        }
        if (seen.Add(shape))
        {
            yield return shape;
        }
    }
}
