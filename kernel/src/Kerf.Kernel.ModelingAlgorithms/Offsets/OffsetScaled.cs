// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Measurement;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

public static partial class OffsetOperations
{
    /// <summary>
    /// Kerf (decision 3631): an offset of a small part that failed, or came out not valid, made again on a copy of the part
    /// scaled up by an exact power of two, its result scaled back by the inverse power and checked at the caller's size. The
    /// engine's tolerances are absolute (OCCT's confusion, 1e-7, above all), so a part 0.1 mm across is worked on at a
    /// thousandth of its size's resolution of one 100 mm across: OCCT's CHE900 part scaled by 1e-3, hollowed 5e-3, came out
    /// a solid that isn't valid, and by 1e-2 or 1e-4 failed. Scaled by 2^k every coordinate, radius, pole, parameter of a
    /// line and tolerance is multiplied exactly (a power of two changes the exponent only), so the copy is the same part in
    /// other units, and its result scaled back is what was made there, to the bit; the offset's distance and the tolerance
    /// asked are scaled with it, so the scaled run is the same problem. Only after a failure: a part at ease at its own size
    /// is never scaled, and the retry costs nothing where the first run succeeds.
    /// </summary>
    internal static class Scaled
    {
        /// <summary>The box diagonal (mm) under which a failed offset is made again scaled: where the confusion is more
        /// than a hundred-millionth of the part, ten times its share of a 100 mm part.</summary>
        internal const double Below = 10;

        /// <summary>The diagonal (mm) the copy is scaled to at least, by the least power of two that reaches it.</summary>
        internal const double To = 400;

        // The tests' hook: told the exponent as each retry starts, on the flow that set it (none outside the tests)
        private static readonly AsyncLocal<Action<int>?> Hook = new();

        /// <summary>For the tests: <paramref name="starting"/> is told the exponent of every scaled retry started on this
        /// flow until the result is disposed.</summary>
        internal static IDisposable OnRetry(Action<int> starting)
        {
            Action<int>? before = Hook.Value;
            Hook.Value = starting;
            return new Restore(() => Hook.Value = before);
        }

        private sealed class Restore(Action restore) : IDisposable
        {
            public void Dispose() => restore();
        }

        /// <summary>
        /// The power of two, k, the part is scaled by (2^k) for its retry: the least that brings its box's diagonal (the box
        /// that isn't optimal, as the tolerance rules measure, decision 3701) to <see cref="To"/> or more; null where the
        /// diagonal is <see cref="Below"/> or more (or the part has no box), as a part of that size isn't retried.
        /// </summary>
        /// <remarks>
        /// With <paramref name="anySize"/> (decision 3554, the checked operations after a failure): at every size, the
        /// power, of either sign, that brings the diagonal to between <see cref="To"/> and twice it; null only where the
        /// part is already there (the copy would be the part).
        /// </remarks>
        internal static int? Exponent(Shape input, bool anySize = false)
        {
            BoundingBox box;
            try
            {
                box = input.BoundsOrThrow(optimal: false);
            }
            catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
            {
                return null;
            }
            if (box.IsEmpty)
            {
                return null;
            }
            double diagonal = box.Minimum.DistanceTo(box.Maximum);
            if (!(diagonal > 0) || !double.IsFinite(diagonal) || (!anySize && diagonal >= Below))
            {
                return null;
            }
            // The least power that brings the diagonal to To or more (to under twice it): the copy is never smaller than the
            // 100 mm part the kernel's absolute tolerances suit
            double k = Math.Ceiling(Math.Log2(To / diagonal));
            // 2^k and every coordinate times it must stay finite: a part smaller than 1e-290 mm isn't retried
            return k is >= 1 and <= 960 || (anySize && k is <= -1 and >= -960) ? (int)k : null;
        }

        /// <summary>
        /// Whether a first run that failed with <paramref name="error"/> may succeed scaled: a failure of the engine's accuracy
        /// (it couldn't build, or what it built isn't valid or lost a face), not a refusal of principle (a wall too thick for
        /// the faces, a join not built, a point whose offset can't be read, a distance within the tolerance, a cancellation).
        /// Told by the code alone: a refusal of principle the engine reports as <c>offset.failed</c> (a sphere of radius 50
        /// moved in by 60, a cylinder of radius 8 moved in by 9) can't be told from a failure of accuracy and is retried once.
        /// </summary>
        internal static bool Retryable(Diagnostic? error)
        {
            if (error is null)
            {
                return false;
            }
            DiagnosticCode code = error.Code;
            return code == OffsetDiagnostics.Failed || code == OffsetDiagnostics.ShellOpen || code == OffsetDiagnostics.FaceLeftOut
                   || code == OffsetDiagnostics.CannotTrimEdges || code == OffsetDiagnostics.CannotFuseVertices
                   || code == OffsetDiagnostics.CannotExtendEdge || code == OffsetDiagnostics.ComputationFailed
                   || code == OffsetDiagnostics.InvalidShellCount || code == OffsetDiagnostics.NonClosedShell
                   || code == OffsetDiagnostics.NotConnectedShell || code == OffsetDiagnostics.MixedConnectivity
                   || code == OffsetDiagnostics.WallFaceFailed
                   || code == DiagnosticCode.InvalidResult || code == DiagnosticCode.NotConverged || code == DiagnosticCode.EngineFault
                   || code.Value.StartsWith("engine.", StringComparison.Ordinal);
        }

        /// <summary>
        /// The offset made on <paramref name="input"/> scaled by 2^<paramref name="k"/>, with <paramref name="distance"/> and
        /// the tolerance scaled alike, its result scaled back, checked valid here, at the caller's size, its volume the scaled
        /// run's times 2^-3k, and its history and diagnostics carried back to the caller's shapes and units; null where any
        /// of that fails (the copy or the scaling back couldn't be made, the scaled run failed or wasn't valid, the result
        /// scaled back isn't valid or holds another volume).
        /// </summary>
        internal static Attempted<T>? Attempt<T>(Shape input, Face[] openings, double distance, OffsetOptions options, int k, string what,
                                                 Rebuild<T> rebuild, CancellationToken cancellationToken)
            where T : struct, IShape<T>
        {
            cancellationToken = Cancellation.Effective(cancellationToken);
            Cancellation.ThrowIfRequested(cancellationToken);
            Hook.Value?.Invoke(k);
            Cancellation.ThrowIfRequested(cancellationToken);
            double factor = Math.ScaleB(1.0, k), inverse = Math.ScaleB(1.0, -k);
            var origin = new Point3D(0, 0, 0);
            if (!input.Transformed(Transform3D.Scale(origin, factor), copyGeometry: true).TryGetValue(out ShapeWithHistory<Shape>? there))
            {
                return null;
            }
            Dictionary<Shape, Shape> copyOf = LocalFrame.Copies(input, there);
            var scaledOpenings = new Face[openings.Length];
            for (int i = 0; i < openings.Length; i++)
            {
                if (!copyOf.TryGetValue(openings[i], out Shape copy) || copy.Type != ShapeKind.Face)
                {
                    return null;
                }
                scaledOpenings[i] = (Face)copy.Oriented(openings[i].Orientation);
            }

            // Checked at its own size too (the engine's validity check), whatever the caller asked: only a valid result is
            // scaled back. Its fits, recorded apart, are said in the caller's units only if its result is the one taken
            OffsetOptions scaledOptions = options with { Tolerance = options.Tolerance * factor, CheckResult = true };
            Result<ShapeWithHistory<T>> made;
            (double Largest, double Tolerance, string What)? fits = null;
            using (InexactFits.Scope attempt = InexactFits.WatchIsolated())
            {
                made = rebuild(there.Shape, scaledOpenings, distance * factor, scaledOptions, null);
                if (attempt.Recorded.Count > 0)
                {
                    fits = (attempt.Recorded.Largest, attempt.Recorded.Tolerance, attempt.Recorded.What);
                }
            }
            Cancellation.ThrowIfRequested(cancellationToken);
            if (!made.TryGetValue(out ShapeWithHistory<T>? local))
            {
                return null;
            }
            Shape localShape = local.Shape.AsShape();
            if (!localShape.Transformed(Transform3D.Scale(origin, inverse), copyGeometry: true).TryGetValue(out ShapeWithHistory<Shape>? home)
                || !home.Shape.TryAs(out T typed)
                || Validity.Problem(home.Shape, what) is not null)
            {
                return null;
            }
            if (localShape.AllSolids().Length > 0)
            {
                // A sanity check of the scaling, not of the result (the validity check and the operation's own checks, at the
                // caller's size, are that): scaled by a power of two, the volume is the scaled run's times 2^-3k to round-off;
                // anything else is a fault of the scaling, never handed on
                double scaledVolume = Volume(localShape) * inverse * inverse * inverse, back = Volume(home.Shape);
                if (!(Math.Abs(back - scaledVolume) <= 1e-9 * Math.Abs(scaledVolume)))
                {
                    return null;
                }
            }

            // What each sub-shape of the scaled run's result became, scaled back
            var resultOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
            foreach (Shape sub in LocalFrame.SubShapes(localShape))
            {
                if (home.History.Modified(sub) is [Shape back])
                {
                    resultOf[sub] = back;
                }
            }
            var givenOf = new Dictionary<Shape, Shape>(ShapeComparer.Same);
            foreach (var (given, copy) in copyOf)
            {
                givenOf[copy] = given;
            }
            Shape Home(Shape s) =>
                givenOf.TryGetValue(s, out Shape given) ? given.Oriented(s.Orientation)
                : resultOf.TryGetValue(s, out Shape moved) ? moved.Oriented(s.Orientation)
                : s;

            var result = new ShapeWithHistory<T>(typed, Carried(local.History, copyOf, resultOf));
            Diagnostic used = Diagnostic.Info(OffsetDiagnostics.Scaled, string.Create(CultureInfo.InvariantCulture,
                    $"{what} was made on a copy of the part scaled by 2^{k} ({factor:G6}), and scaled back: at its own size the offset failed or wasn't valid, as the kernel's tolerances are absolute and suit a part some hundreds of mm across. The result is checked at the part's own size as any is."))
                .WithValue("exponent", k).WithValue("factor", factor);
            ImmutableArray<Diagnostic> carried = [used, .. made.Diagnostics.Select(d => Back(d, Home)).OfType<Diagnostic>()];
            return new Attempted<T>(result, carried, fits is { } f ? () => InexactFits.Report(f.Largest * inverse, f.Tolerance * inverse, f.What) : null);
        }

        /// <summary>
        /// The note that the scaled retry was made and failed too, for the first failure's diagnostics: an info where that
        /// failure is said; a warning where the first result, not valid, is given unchecked (<paramref name="invalidKept"/>),
        /// as a result handed on as a success must say it isn't valid where that is known.
        /// </summary>
        internal static Diagnostic FailedToo(int k, string what, bool invalidKept)
        {
            string message = string.Create(CultureInfo.InvariantCulture,
                $"{what} was also tried on a copy of the part scaled by 2^{k} ({Math.ScaleB(1.0, k):G6}), as the kernel's tolerances are absolute and suit a part some hundreds of mm across; that failed too.");
            Diagnostic note = invalidKept
                ? Diagnostic.Warning(OffsetDiagnostics.Scaled, message + " The result given, unchecked as asked, isn't valid: it was checked because the part is small enough to be retried.")
                : Diagnostic.Info(OffsetDiagnostics.Scaled, message);
            return note.WithValue("exponent", k).WithValue("factor", Math.ScaleB(1.0, k));
        }

        /// <summary>
        /// <paramref name="made"/> with <paramref name="note"/> after its diagnostics, and after it <paramref name="retryRefused"/>,
        /// why the retry's result was refused: an error after a failure, a warning on a result given unchecked.
        /// </summary>
        internal static Result<ShapeWithHistory<T>> Noted<T>(Result<ShapeWithHistory<T>> made, Diagnostic note, Diagnostic? retryRefused = null)
            where T : struct, IShape<T>
        {
            ImmutableArray<Diagnostic> diagnostics = [.. made.Diagnostics, note];
            if (retryRefused is not null)
            {
                Diagnostic said = retryRefused with { Message = "The retry on the scaled copy, scaled back, was refused: " + retryRefused.Message };
                diagnostics = diagnostics.Add(made.IsSuccess && said.IsError ? said with { Severity = Severity.Warning } : said);
            }
            if (made.TryGetValue(out ShapeWithHistory<T>? value))
            {
                return Result<ShapeWithHistory<T>>.Success(value, diagnostics);
            }
            return made.TryGetInvalid(out ShapeWithHistory<T>? invalid)
                ? Result<ShapeWithHistory<T>>.Invalid(invalid, diagnostics)
                : Result<ShapeWithHistory<T>>.Failure(diagnostics);
        }

        // A diagnostic of the scaled run, for the caller: the approximation warning is dropped (its figures are said again,
        // scaled back, from the fits recorded); those that carry no length (counts, a box held coarser, a walk at its bound)
        // are kept, naming the caller's shapes; any other is kept only if its message has no figure and it carries no value,
        // and otherwise said without its figures, which are in the copy's units
        private static Diagnostic? Back(Diagnostic d, Func<Shape, Shape> home)
        {
            if (d.Code == GeometryDiagnostics.ConversionInexact)
            {
                return null;
            }
            Diagnostic named = d.Shapes.IsEmpty ? d : d.WithShapes(d.Shapes.Select(home));
            if (d.Code == BoxFallbacks.Code || d.Code == GeometryDiagnostics.WalkAtBound)
            {
                return named;
            }
            if (d.Values.IsDefaultOrEmpty && !d.Message.Any(char.IsAsciiDigit))
            {
                return named;
            }
            return named with
            {
                Message = $"{d.Code.Value}, from the run on the scaled copy: its message and figures, in the copy's units, aren't given.",
                Values = [],
            };
        }

        private static double Volume(Shape shape)
        {
            var properties = new global::Kerf.Engine.Measurement.Properties();
            global::Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeProperties(shape, properties);
            return properties.Mass();
        }

        // What the scaled run says of each copy, said of the given sub-shape it copies, its images scaled back (as LocalFrame
        // carries a moved run's). A copy the run says nothing of is in the result as it was where it is a sub-shape of it
        private static ShapeHistory Carried(ShapeHistory history, Dictionary<Shape, Shape> copyOf, Dictionary<Shape, Shape> resultOf)
        {
            var entries = new List<ShapeHistoryEntry>();
            ImmutableArray<Shape> Back(IEnumerable<Shape> images) =>
                [.. images.Select(i => resultOf.TryGetValue(i, out Shape m) ? m.Oriented(i.Orientation) : i)];
            foreach (var (given, copy) in copyOf)
            {
                IReadOnlyList<Shape> modified = history.Modified(copy);
                if (modified.Count > 0)
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Modified, Back(modified)));
                }
                else if (resultOf.TryGetValue(copy, out Shape kept))
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Modified, [kept]));
                }
                IReadOnlyList<Shape> generated = history.Generated(copy);
                if (generated.Count > 0)
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Generated, Back(generated)));
                }
                if (history.IsRemoved(copy))
                {
                    entries.Add(new ShapeHistoryEntry(given, ShapeHistoryKind.Removed, []));
                }
            }
            return ShapeHistory.Create(entries);
        }
    }

    /// <summary>
    /// A scaled retry's result (decision 3631), scaled back: the shape and its history, its diagnostics in the caller's
    /// units (the info <c>offset.scaled</c> first), and the report of its fits, made when it is taken.
    /// </summary>
    internal sealed record Attempted<T>(ShapeWithHistory<T> Made, ImmutableArray<Diagnostic> Diagnostics, Action? ReportFits)
        where T : struct, IShape<T>
    {
        /// <summary>The result as the operation's success, with <paramref name="more"/> after its diagnostics; its fits
        /// reported now, in the caller's units.</summary>
        public Result<ShapeWithHistory<T>> Taken(ImmutableArray<Diagnostic> more = default)
        {
            ReportFits?.Invoke();
            return Result<ShapeWithHistory<T>>.Success(Made, more.IsDefaultOrEmpty ? Diagnostics : [.. Diagnostics, .. more]);
        }
    }
}
