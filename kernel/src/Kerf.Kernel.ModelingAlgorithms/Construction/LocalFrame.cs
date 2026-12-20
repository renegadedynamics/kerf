// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 97903): an operation run on a copy of its input moved near the origin, its result moved back. The
/// algorithms' tolerances are absolute (OCCT's 1e-7 above all), and the coordinates far from the origin are rounded to
/// about 2.2e-16 of their size: 1e8 away that is 2.2e-8, a fifth of 1e-7, and a fillet of radius 0.5 failed there that
/// built at the origin. Near the origin the input is used as it is; further than <see cref="FarFactor"/> times its size
/// it is translated by a vector rounded to a power of two no smaller than its size, so that every coordinate's
/// difference from it is exact (Sterbenz's lemma: within a factor of two, or the grid's alignment) and adding it back
/// restores what the operation left as it was bit for bit (B-spline poles and analytic surfaces' placements alike: a
/// translation adds to points only, weights, knots, directions and parameters unchanged). Where the copy's operation
/// fails and the shape's own succeeds, the shape's own is taken.
/// </summary>
/// <remarks>
/// The history runs from the given shape's sub-shapes to the result's; the diagnostics name the given shape's sub-shapes
/// and the result's, and their messages, written where the operation ran, say that their coordinates are relative to the
/// translation (lengths, radii and tolerances are the same in both places).
/// </remarks>
internal static class LocalFrame
{
    /// <summary>How many times its size a shape's furthest coordinate may be before it is moved to the origin to be worked on.</summary>
    internal const double FarFactor = 1024;

    /// <summary>The translation that brings <paramref name="shape"/> near the origin, or null where it is near already (or
    /// has no bounds).</summary>
    internal static Vector3D? Shift(Shape shape)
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
        if (box.IsEmpty)
        {
            return null;
        }
        Point3D lo = box.Minimum, hi = box.Maximum;
        double reach = Math.Max(Math.Max(Math.Max(Math.Abs(lo.X), Math.Abs(hi.X)), Math.Max(Math.Abs(lo.Y), Math.Abs(hi.Y))),
                                Math.Max(Math.Abs(lo.Z), Math.Abs(hi.Z)));
        double size = lo.DistanceTo(hi);
        if (!double.IsFinite(reach) || !(size > 0) || !(reach > FarFactor * size))
        {
            return null;
        }
        // A power of two at least the size: the centre rounded to it is a few bits, which subtract and add back exactly
        double grid = Math.Pow(2, Math.Ceiling(Math.Log2(size)));
        static double Rounded(double c, double g) => Math.Round(c / g) * g;
        var centre = new Vector3D(Rounded(0.5 * (lo.X + hi.X), grid), Rounded(0.5 * (lo.Y + hi.Y), grid), Rounded(0.5 * (lo.Z + hi.Z), grid));
        return centre * -1;
    }

    /// <summary>
    /// <paramref name="operation"/> run on <paramref name="input"/> moved by <paramref name="shift"/>, given a map from the
    /// input's sub-shapes to the copy's, and its result moved back; <paramref name="inPlace"/> (the operation where the
    /// input is, not moved again) where the copy can't be made, or where the copy's fails and that succeeds.
    /// </summary>
    internal static Result<ShapeWithHistory<Shape>> Run(Shape input, Vector3D shift,
                                                       Func<Shape, Func<Shape, Shape>, Result<ShapeWithHistory<Shape>>> operation,
                                                       Func<Result<ShapeWithHistory<Shape>>> inPlace)
    {
        if (!input.Transformed(Transform3D.Translation(shift), copyGeometry: true).TryGetValue(out ShapeWithHistory<Shape>? there))
        {
            return inPlace();
        }
        var copyOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        var givenOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (Shape sub in SubShapes(input))
        {
            if (there.History.Modified(sub) is [Shape copy])
            {
                copyOf[sub] = copy;
                givenOf[copy] = sub;
            }
        }
        Shape ToCopy(Shape given) =>
            copyOf.TryGetValue(given, out Shape copy) ? copy.Oriented(given.Orientation) : given;

        // The copy's fits kept past their tolerance are recorded on their own, and said only if the copy's result is the one
        // given: a copy that failed, its place taken by the run in place, leaves no warning of its own in that result
        Result<ShapeWithHistory<Shape>> made;
        (double Largest, double Tolerance, string What)? fits = null;
        if (InexactFits.IsWatched)
        {
            using InexactFits.Scope attempt = InexactFits.WatchIsolated();
            made = operation(there.Shape, ToCopy);
            if (attempt.Recorded.Count > 0)
            {
                fits = (attempt.Recorded.Largest, attempt.Recorded.Tolerance, attempt.Recorded.What);
            }
        }
        else
        {
            made = operation(there.Shape, ToCopy);
        }
        if (!made.IsSuccess && inPlace() is { IsSuccess: true } here)
        {
            // Where the copy fails and the shape itself doesn't, the shape's result is taken: moving it never loses a result
            // (a sweep 1e8 away asked for 1e-7, whose path's poles the copy rounded by 7e-9, came out not valid near the
            // origin and valid, its faces' tolerance said, where it is)
            return here;
        }
        if (fits is { } fit)
        {
            // The worst of them, said as the copy's work would have said it
            InexactFits.Report(fit.Largest, fit.Tolerance, fit.What);
        }
        var back = new Vector3D(-shift.X, -shift.Y, -shift.Z);
        string note = string.Create(CultureInfo.InvariantCulture,
            $" (It was worked out with the shape moved by ({shift.X:G17}, {shift.Y:G17}, {shift.Z:G17}), near the origin, where its coordinates keep their digits: a point in this message is in that place; add ({back.X:G17}, {back.Y:G17}, {back.Z:G17}) for the shape's own.)");

        // The result moved back, with what each of its sub-shapes became
        var resultOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        ShapeWithHistory<Shape>? Back(ShapeWithHistory<Shape> local)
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
            return new ShapeWithHistory<Shape>(home.Shape, Carried(local.History));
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

        ShapeWithHistory<Shape>? built = made.TryGetValue(out ShapeWithHistory<Shape>? value) ? Back(value)
            : made.TryGetInvalid(out ShapeWithHistory<Shape>? invalid) ? Back(invalid) : null;
        if ((made.IsSuccess || made.TryGetInvalid(out _)) && built is null)
        {
            // Not moved back: what was made can't be given, which is said, never the copy in the wrong place
            return Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(ConstructionDiagnostics.TransformFailed,
                "The result, worked out near the origin, couldn't be moved back to where the shape is."));
        }

        Shape Home(Shape s) =>
            givenOf.TryGetValue(s, out Shape given) ? given.Oriented(s.Orientation)
            : resultOf.TryGetValue(s, out Shape moved) ? moved.Oriented(s.Orientation)
            : s;
        ImmutableArray<Diagnostic> diagnostics = [.. made.Diagnostics.Select(d =>
            (d.Shapes.IsEmpty ? d : d.WithShapes(d.Shapes.Select(Home))) with { Message = d.Message + note })];
        if (made.IsSuccess)
        {
            return Result<ShapeWithHistory<Shape>>.Success(built!, diagnostics);
        }
        return built is not null
            ? Result<ShapeWithHistory<Shape>>.Invalid(built, diagnostics)
            : Result<ShapeWithHistory<Shape>>.Failure(diagnostics);
    }

    private static readonly ImmutableArray<ShapeKind> Kinds =
        [ShapeKind.CompositeSolid, ShapeKind.Solid, ShapeKind.Shell, ShapeKind.Face, ShapeKind.Wire, ShapeKind.Edge, ShapeKind.Vertex];

    private static IEnumerable<Shape> SubShapes(Shape shape)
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
