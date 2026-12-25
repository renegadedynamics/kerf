// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Text;
using Kerf.Engine.Classification;
using Kerf.Engine.Exchange.Brep;
using Kerf.Engine.Exchange.Brep.Binary;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;

namespace Kerf.Exchange;

/// <summary>BREP, OCCT's own format of shapes: text or binary (OCCT's BRepTools and BinTools).</summary>
public static class Brep
{
    // The binary format's first line after a line end (BinTools_ShapeSet), which text's never is
    private static ReadOnlySpan<byte> BinaryHeader => "Open CASCADE Topology V"u8;

    // The types whose placements HasScale checks
    private static readonly ShapeKind[] ScaleTypes = [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid];

    /// <summary>
    /// The shape of BREP data, text or binary (recognised by its first line), within <see cref="ReadLimits.MaxBytes"/>.
    /// The shape keeps any meshes stored with it; the public API reads them only through <see cref="Brep.Write"/>.
    /// </summary>
    /// <remarks>
    /// The read is bounded by what the data makes it do, not only by its size (decisions 2693 to 2697, 2687): the items
    /// its table of placements makes (<see cref="ReadLimits.MaxPlacementItems"/>); the steps of its walks where shapes are
    /// listed many times over, of each edge's curves and of version-1 faces (<see cref="ReadLimits.MaxTraversalSteps"/>); the
    /// sub-shapes its table of shapes lists, each built as it is read (<see cref="ReadLimits.MaxSubShapes"/>); and, where
    /// the root's placement has a scale, the sub-shapes of the copy that makes it part of the geometry
    /// (<see cref="ReadLimits.MaxExpandedShapes"/>, a refusal that gives the <c>scale</c> too). Each is counted before the
    /// work, and past its limit the data is refused with <c>exchange.limit-exceeded</c>, its <c>count</c> and
    /// <c>limit</c>. Cancellation is heard throughout, within one entry of the table too (decision 2689). A root scaled
    /// uniformly is made part of the geometry, and said: the warning <see cref="ExchangeDiagnostics.RootScaled"/>, with the <c>scale</c>
    /// (decision 2691). Nothing is written to the console: where OCCT's readers write a line ("Not a TShape table"), the
    /// failure gives it (decision 2690).
    /// A placement that isn't rigid (a shear, or a scale that differs along its axes), which OCCT squares up without a
    /// word, is refused with <c>exchange.malformed</c> and the placement's number as <c>placement</c> (decision 2698); a
    /// turn written to ten or more significant digits is read as the turn, at the root and below it, and a uniform scale
    /// within 1e-9 of one, which can't be told from such a turn, is read as the turn too. Each item of a placement
    /// composed in the walks is counted by its power's bits, and a placement whose items' powers would pass the
    /// 2,147,483,647 an item holds, which OCCT wraps without a word, is <c>exchange.malformed</c> with the <c>power</c>
    /// (decision 2699).
    /// </remarks>
    /// <returns>
    /// The shape, with the warning <c>exchange.root-scaled</c> where its root was scaled; or a failure:
    /// <c>exchange.malformed</c>, <c>exchange.limit-exceeded</c>; <c>kerf.engine-fault</c> for a fault of the reader's own.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<Shape> Read(Stream stream, ReadLimits? limits = null, CancellationToken cancellationToken = default)
        => Read(stream, limits, (BrepBudget?)null, cancellationToken);

    /// <summary>
    /// <see cref="Read(Stream, ReadLimits?, CancellationToken)"/> charging a budget shared between reads (decision 2688):
    /// the read is bounded by what is left of <paramref name="budget"/> as well as by <paramref name="limits"/>, each count
    /// by the smaller, and on return (a shape, a failure, or cancellation) the budget is charged what the read counted:
    /// its placement items, walk steps and sub-shapes listed. A caller reading many shapes passes one budget to each read,
    /// so they are bounded together in one read of each; or reads with a budget that bounds nothing
    /// (<see cref="long.MaxValue"/> in each) to learn what a read counts.
    /// </summary>
    /// <remarks>
    /// A read refused past what was left of the budget, rather than its own limit, is <c>exchange.limit-exceeded</c> with
    /// what was left as its <c>limit</c>, names the budget's allowance in its words, and leaves that allowance in
    /// <see cref="BrepBudget.Exceeded"/>. See the other form for everything else the read does.
    /// </remarks>
    /// <returns>
    /// The shape, or a failure: <c>exchange.malformed</c>, <c>exchange.limit-exceeded</c>; <c>kerf.engine-fault</c> for a fault
    /// of the reader's own.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="InvalidOperationException"><paramref name="budget"/> is being charged by another read.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<Shape> Read(Stream stream, ReadLimits? limits, BrepBudget? budget, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        limits ??= ReadLimits.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        if (budget is null)
        {
            using OperationContext.Scope own = BrepReadBudget.Enter(limits.MaxPlacementItems, limits.MaxTraversalSteps, limits.MaxSubShapes);
            return Read(stream, limits, BrepReadBudget.Current!, cancellationToken);
        }

        // The smaller of each limit and what is left of the budget, named as the caller set it (decision 2688)
        (long items, long steps, long subShapes) = budget.Begin();
        BrepReadBudget? counts = null;
        try
        {
            using OperationContext.Scope shared = BrepReadBudget.Enter(
                Bound(limits.MaxPlacementItems, "ReadLimits.MaxPlacementItems", items, "BrepBudget.PlacementItems"),
                Bound(limits.MaxTraversalSteps, "ReadLimits.MaxTraversalSteps", steps, "BrepBudget.TraversalSteps"),
                Bound(limits.MaxSubShapes, "ReadLimits.MaxSubShapes", subShapes, "BrepBudget.SubShapes"));
            counts = BrepReadBudget.Current!;
            return Read(stream, limits, counts, cancellationToken);
        }
        finally
        {
            budget.End(counts?.PlacementItems ?? 0, counts?.WalkSteps ?? 0, counts?.SubShapes ?? 0, SharedExceeded(counts));
        }
    }

    // A count's bound: the read's own limit, or what is left of the budget where that is smaller
    private static BrepReadBudget.Bound Bound(long limit, string limitName, long left, string leftName)
        => left < limit ? new(left, leftName, true) : new(limit, limitName, false);

    // The budget's allowance that refused the read, if one did
    private static BrepCountKind? SharedExceeded(BrepReadBudget? counts) => counts?.Exceeded switch
    {
        BrepReadBudget.Count.PlacementItems when counts.PlacementItemsBound.Shared => BrepCountKind.PlacementItems,
        BrepReadBudget.Count.WalkSteps when counts.WalkStepsBound.Shared => BrepCountKind.TraversalSteps,
        BrepReadBudget.Count.SubShapes when counts.SubShapesBound.Shared => BrepCountKind.SubShapes,
        _ => null,
    };

    // The read within the budget in force (decisions 2693 to 2699, 2687 to 2690)
    private static Result<Shape> Read(Stream stream, ReadLimits limits, BrepReadBudget budget, CancellationToken cancellationToken)
    {
        // The engine's own guards on a shape refuse the read with its limit, as STEP's do (decisions 2892, 2697)
        using OperationContext.Scope inRead = ReadLimitExceededException.EnterRead();
        Shape shape;
        try
        {
            using MemoryStream data = ExchangeTree.ReadAll(stream, limits.MaxBytes, cancellationToken);
            ReadOnlySpan<byte> bytes = data.GetBuffer().AsSpan(0, (int)data.Length);
            var range = new ProgressIndicator(cancellationToken).Start();
            if (bytes.TrimStart("\r\n"u8).StartsWith(BinaryHeader))
            {
                BinTools.Read(out shape, data, range);
            }
            else
            {
                string text = Encoding.Latin1.GetString(bytes);
                var reader = new StringReader(text);
                StreamUtilities.SetInputLength(reader, text.Length);
                BrepTools.Read(out shape, reader, range);
            }

            Cancellation.ThrowIfRequested(cancellationToken);
            if (shape.IsDefault)
            {
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, "The BREP data holds no shape." + Said(budget)));
            }

            if (budget.Notes.Count > 0)
            {
                // A reader that found a table missing and read on (decision 2690): no data OCCT writes does, and what was
                // read after it may not be what the data says
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, "The BREP data's tables aren't where OCCT writes them, so the shape read may not be the data's." + Said(budget)));
            }

            // Kerf (unit 15E17, decision 2452): a shape's placement with a scale, which the kernel's operations don't hold
            // under, is made part of the geometry where it is the root's own; anywhere below, the data is refused. The
            // check walks every sub-shape at every place it is used, so it is counted first (decision 2694)
            Shape inner = shape.Located(new Placement());
            (long steps, long uses) = budget.ExplorationSteps(inner, ScaleTypes);
            budget.ChargeWalk(steps, BrepReadBudget.ScaleWalk);
            // The copy that makes a root's scale part of the geometry holds each sub-shape at every place it is used, as a
            // STEP read's scaled copies do: counted with the check's steps, so refused before the check is walked (decision 2695)
            double scale = shape.Placement.Transform.ScaleFactor;
            bool scaled = Math.Abs(Math.Abs(scale) - 1.0) > Placement.ScalePrec();
            if (!(double.IsNormal(scale) && double.IsNormal(scale * scale * scale)))
            {
                // A scale no entry of the table may hold (decision 2698's test of its determinant), made by composing
                // scaling placements, as a large power or a product of entries each scaled by 1e-60 does: zero would fold
                // the shape to a point without a word (decision 2699)
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, FormattableString.Invariant(
                    $"The BREP data places its shape with a scale of {scale:G3}, past what Kerf can compute (made by composing scaling placements, as a large power or a product of tiny scales does), which would make the shape a point or fill all space. The data is refused as malformed.")));
            }

            if (scaled && uses > limits.MaxExpandedShapes)
            {
                // with the scale, which tells this refusal from any other past a limit (decision 2691)
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, FormattableString.Invariant(
                        $"The BREP data places its shape with a scale of {scale:G}, which Kerf makes part of the geometry by a copy holding {uses} sub-shapes, each at every place the shape uses it, more than the limit of {limits.MaxExpandedShapes} (ReadLimits.MaxExpandedShapes). Data this small that needs so large a copy may be made to fill memory; a real shape this large can be read with a higher limit, or scaled after it is read unscaled."))
                    .WithValue("count", uses).WithValue(DiagnosticValue.Limit, limits.MaxExpandedShapes).WithValue("scale", scale));
            }

            // A mirror is made part of the geometry likewise, by a copy (decision 3659): counted as a scale's is
            bool mirrored = MirroredPlacements.Holds(inner, out bool inside) || shape.Placement.Transform.IsNegative;
            if (mirrored && !scaled && uses > limits.MaxExpandedShapes)
            {
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, FormattableString.Invariant(
                        $"The BREP data places a shape by a mirror, which Kerf makes part of the geometry by a copy holding up to {uses} sub-shapes, each at every place the shape uses it, more than the limit of {limits.MaxExpandedShapes} (ReadLimits.MaxExpandedShapes). Data this small that needs so large a copy may be made to fill memory; a real shape this large can be read with a higher limit."))
                    .WithValue("count", uses).WithValue(DiagnosticValue.Limit, limits.MaxExpandedShapes));
            }

            if (ScaleBelow(inner) is { } below)
            {
                // A scale this near one may be a turn written short, and the words say so (decision 2698, review 2's N1): its
                // table's entries within RigidTolerance of a turn were squared up as they were read, so it is a real scale
                // or a turn whose columns' lengths stray together, which rounding seldom does
                double off = Math.Abs(Math.Abs(below) - 1.0);
                string message = off <= ShortTurn
                    ? FormattableString.Invariant($"The BREP data places a shape inside it with a scale of {below:R}, {off:G3} from one, which Kerf doesn't take below the root, so the data is refused: scale its geometry instead. A scale this near one may also be a turn written to fewer than ten significant digits whose columns' lengths all stray from one by more than the {BrepReadBudget.RigidTolerance:G} Kerf squares up (OCCT writes fifteen digits); Kerf can't tell the two apart.")
                    : double.IsFinite(below)
                    ? FormattableString.Invariant($"The BREP data places a shape inside it with a scale of {below:G6}, which Kerf doesn't take: scale its geometry instead.")
                    : "The BREP data places a shape inside it with a scale past what a number holds (made by composing scaling placements, as a large power or a product of tiny scales does), which Kerf doesn't take, and which no geometry could.";
                Diagnostic refused = Diagnostic.Error(ExchangeDiagnostics.Malformed, message);
                // a value is a finite number: a scale that isn't is said in the words alone
                return Result<Shape>.Failure(double.IsFinite(below) ? refused.WithValue("scale", below) : refused);
            }

            // A mirror or a scale made part of the geometry may approximate a curve that has no exact form: said, below and here
            using InexactFits.Scope fits = InexactFits.Watch();
            ImmutableArray<Diagnostic> warnings = [];
            if (mirrored && MirroredPlacements.TurnsASolidIn(shape, Encloses))
            {
                warnings = [Diagnostic.Warning(ExchangeDiagnostics.MirrorInside,
                    "The BREP data places a solid by a mirror that whoever wrote it had allowed for, as by reversing the solid. Kerf makes the mirror part of the solid's geometry and reverses its faces with it, as Moved does, so the solid is read inside out, its volume less than zero: reverse it.")];
            }

            if (inside)
            {
                Shape settled = MirroredPlacements.SettledInside(scaled ? inner : shape, Encloses, new ShellsWithin().Within, IsValid, out bool unclear);
                if (unclear)
                {
                    warnings = [.. warnings, Diagnostic.Warning(ExchangeDiagnostics.MirrorInside,
                        "The BREP data places faces of a shell by a mirror, and nothing tells which side of them is outside: a shell of the solid isn't closed, or is inside a void, or its faces don't all meet at shared edges, or the edges they share say both, or the solid wouldn't be valid with them turned. That shell is read as the data holds it, and its volume and its mesh may not agree on which way it faces: mirror the part that was placed so where it was made.")];
                }

                if (!scaled)
                {
                    return Result<Shape>.Success(settled, warnings);
                }

                inner = settled;
            }
            else if (mirrored)
            {
                inner = MirroredPlacements.Settled(inner);
            }

            if (shape.Placement.IsIdentity)
            {
                return Result<Shape>.Success(mirrored ? inner.Oriented(shape.Orientation) : shape, [.. warnings, .. Inexact(fits)]);
            }

            if (scaled)
            {
                try
                {
                    // Said, not silent (decision 2691): the shape read is the data's scaled, which a caller placing it
                    // where it took the data to be rigid may not want
                    Shape placed = global::Kerf.Engine.Construction.Api.Transform.Placed(inner, shape.Placement);
                    return Result<Shape>.Success(placed, [.. warnings, .. Inexact(fits), Diagnostic.Warning(ExchangeDiagnostics.RootScaled, FormattableString.Invariant(
                            $"The BREP data places its shape with a scale of {scale:G}, which Kerf has made part of the geometry: the shape read is the data's shape scaled by it, as OCCT places it, at its root placement's turn and move without the scale. Kerf's operations don't take a scaled placement (a scale below the root is refused)."))
                        .WithValue("scale", scale)]);
                }
                catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
                {
                    // A scale so large or small that the geometry can't take it, which threw (decision 2697)
                    Cancellation.ThrowIfRequested(cancellationToken);
                    return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, FormattableString.Invariant(
                        $"The BREP data places its shape with a scale of {scale:G}, which Kerf couldn't make part of its geometry: its numbers would pass what the geometry can hold. A scale this far from one is likely damaged data.")));
                }
            }

            Shape whole = global::Kerf.Engine.Construction.Api.Transform.Placed(inner, shape.Placement);
            return Result<Shape>.Success(whole, [.. warnings, .. Inexact(fits)]);

            static ImmutableArray<Diagnostic> Inexact(InexactFits.Scope fits) => fits.Recorded.Warning() is { } inexact ? [inexact] : [];
        }
        catch (ReadLimitExceededException e)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, e.Message)
                .WithValue("count", e.Count).WithValue(DiagnosticValue.Limit, e.Limit));
        }
        catch (BrepDataRefusedException e)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            Diagnostic refused = Diagnostic.Error(ExchangeDiagnostics.Malformed, e.Message).WithValue("placement", e.Placement);
            if (e.Departure is { } departure && double.IsFinite(departure))
            {
                refused = refused.WithValue("departure", departure);
            }

            if (e.Power is { } power)
            {
                refused = refused.WithValue("power", power);
            }

            return Result<Shape>.Failure(refused);
        }
        catch (Exception e) when (e is not OperationCanceledException && Overflowed(e) is { } overflow)
        {
            // An item composed in the read's walks, its own or the engine's, to a power past what it holds (decision 2699)
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<Shape>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, FormattableString.Invariant(
                    $"The BREP data's placements compose an item to the power {overflow.Power}, past the {int.MaxValue} either way that an item holds (as in OCCT, 32 bits): a datum meets itself, from one level of the shape to the next, so many times over that the power can't be held. OCCT would wrap it without a word, placing the shapes as the data doesn't say; no writer writes such data, so it is refused as malformed."))
                .WithValue("power", overflow.Power));
        }
        catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<Shape>.Failure(ExchangeTree.BadData(e, "BREP"));
        }
        catch (Exception e) when (Kerf.Engine.Foundation.FailureDiagnostics.IsBug(e))
        {
            // A fault of the reader's own, met on data that is likely damaged: said with the fault's code, never thrown
            // (decisions 2889, 2697)
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<Shape>.Failure(ExchangeTree.ReaderFault(e, "BREP"));
        }
    }

    // A power past what an item holds, met where placements were composed, however the readers wrapped it
    private static PowerOverflowException? Overflowed(Exception? e)
    {
        for (; e is not null; e = e.InnerException)
        {
            if (PowerOverflowException.In(e) is { } overflow)
            {
                return overflow;
            }
        }

        return null;
    }

    // What the readers said where OCCT writes to the console, for the failure's words (decision 2690)
    private static string Said(BrepReadBudget budget) => budget.Notes.Count == 0
        ? ""
        : " Its reader said: " + string.Join("; ", budget.Notes.Select(n => "\"" + n.Trim() + "\"")) + ".";

    // The scale of a placement within which a scale below the root may be a turn written short: a turn written to six
    // digits strays by about 5e-7
    private const double ShortTurn = 1e-6;

    // The scale of the first shape in the shape placed with one, or null. Its explorers hear the cancellation, as does
    // the loop over what they find, every 256 steps: a step may compose a placement of a thousand items (decision 2696)
    private static double? ScaleBelow(in Shape shape) => PlacedBelow(shape, static scale => Math.Abs(Math.Abs(scale) - 1.0) > 1e-14);

    // The volume a closed shell or a solid encloses, less than zero if it faces inwards. Asked two ways, by the integral and by a
    // point far away, and zero, not told, unless both say the same
    private static double Encloses(Shape shape)
    {
        Shape solid = shape.Type == ShapeKind.Shell ? Solid.Create([(Shell)shape]) : shape;
        double volume = MassPropertiesBuilder.VolumeProperties(solid).Mass();
        Containment far = SolidClassifier.InfinitePointState(solid, Precision.Confusion());
        return (volume > 0 && far == Containment.Out) || (volume < 0 && far == Containment.In) ? volume : 0;
    }

    private static bool IsValid(Shape shape) => new Analyzer(shape, true).IsValid();

    // Whether closed shells are inside each other, each shell's box and classifier kept
    private sealed class ShellsWithin
    {
        private readonly Dictionary<Shape, (Box Box, SolidClassifier? Classifier, bool Inwards)> _shells = new(ShapeHasher.Instance);

        // By the first three points of the inner's vertices and edges that aren't on the outer; null, not told, if all are or they
        // don't agree. The boxes tell only that shells are apart: a box may be wider than its shell
        internal bool? Within(Shape outer, Shape inner)
        {
            Cancellation.ThrowIfRequested();
            var around = Of(outer, classify: false);
            if (around.Box.IsOut(Of(inner, classify: false).Box))
            {
                return false;
            }

            around = Of(outer, classify: true);
            bool? found = null;
            int asked = 0;
            for (var vertices = new Explorer(inner, ShapeKind.Vertex); vertices.More(); vertices.Next())
            {
                var vertex = ShapeCasts.Vertex(vertices.Current());
                if (Told(Side(Tool.Pnt(vertex), Tool.Tolerance(vertex))))
                {
                    return found;
                }
            }

            for (var edges = new Explorer(inner, ShapeKind.Edge); edges.More(); edges.Next())
            {
                var edge = ShapeCasts.Edge(edges.Current());
                if (Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
                    continue;
                }

                foreach (double part in new[] { 0.31, 0.68 })
                {
                    if (Told(Side(curve.Value(first + part * (last - first)), Tool.Tolerance(edge))))
                    {
                        return found;
                    }
                }
            }

            return found;

            // Whether enough has been asked
            bool Told(bool? side)
            {
                if (side is null)
                {
                    return false;
                }

                if (asked++ > 0 && found != side)
                {
                    found = null;
                    return true;
                }

                found = side;
                return asked == 3;
            }

            bool? Side(in Geometry.Point3D point, double tolerance)
            {
                around.Classifier!.Perform(point, tolerance);
                // Which side is in is the other way about for one that faces inwards
                return around.Classifier.State() is Containment.In or Containment.Out ? around.Classifier.State() == Containment.In ^ around.Inwards : null;
            }
        }

        private (Box Box, SolidClassifier? Classifier, bool Inwards) Of(Shape shell, bool classify)
        {
            if (!_shells.TryGetValue(shell, out var kept))
            {
                Box box = new();
                Kerf.Engine.Measurement.Bounds.Add(shell, ref box, false);
                kept = (box, null, false);
            }

            if (classify && kept.Classifier is null)
            {
                var solid = Solid.Create([(Shell)shell]);
                kept = (kept.Box, new SolidClassifier(solid), SolidClassifier.InfinitePointState(solid, Precision.Confusion()) == Containment.In);
            }

            return _shells[shell] = kept;
        }
    }

    private static double? PlacedBelow(in Shape shape, Func<double, bool> asked)
    {
        int found = 0;
        foreach (ShapeKind type in ScaleTypes)
        {
            for (var exp = new Explorer(shape, type, ShapeKind.Shape, hearCancel: true); exp.More(); exp.Next())
            {
                if ((++found & 0xFF) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                double scale = exp.Current().Placement.Transform.ScaleFactor;
                if (asked(scale))
                {
                    return scale;
                }
            }
        }

        return null;
    }

    /// <summary>
    /// <see cref="Read(Stream, ReadLimits?, CancellationToken)"/> with its input read asynchronously: the stream's bytes
    /// are read into memory without blocking a thread (up to <see cref="ReadLimits.MaxBytes"/> and one more, so data past
    /// the limit is refused as the synchronous form refuses it), then parsed synchronously, on the thread the read
    /// finished on. The same result as the synchronous form.
    /// </summary>
    /// <returns>The shape, or a failure: <c>exchange.malformed</c>, <c>exchange.limit-exceeded</c>.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result<Shape>> ReadAsync(Stream stream, ReadLimits? limits = null, CancellationToken cancellationToken = default)
        => ReadAsync(stream, limits, null, cancellationToken);

    /// <summary>
    /// <see cref="Read(Stream, ReadLimits?, BrepBudget?, CancellationToken)"/> with its input read asynchronously, as the
    /// other asynchronous form reads it: the budget is charged when the parse ends.
    /// </summary>
    /// <returns>The shape, or a failure: <c>exchange.malformed</c>, <c>exchange.limit-exceeded</c>.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="InvalidOperationException">
    /// <paramref name="budget"/> is being charged by another read: not thrown, but the task faults with it.
    /// </exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result<Shape>> ReadAsync(Stream stream, ReadLimits? limits, BrepBudget? budget, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        limits ??= ReadLimits.Default;
        return MemorySpool.ReadThenAsync(stream, limits.MaxBytes, data => Read(data, limits, budget, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Write"/> with its output written asynchronously: the BREP is built in memory, synchronously, on the
    /// caller's thread, then written to the stream without blocking a thread, and the stream flushed. The same bytes as
    /// the synchronous form; nothing is written on a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="ArgumentException">The shape is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(Shape shape, Stream stream, BrepWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        if (shape.IsDefault)
        {
            throw new KernelArgumentException("The shape is null.", nameof(shape));
        }

        return MemorySpool.WriteThenAsync(stream, data => Write(shape, data, options), cancellationToken);
    }

    /// <summary>
    /// Writes a shape as BREP: OCCT's text (the current version, LF line ends, no Draw header line) or its binary
    /// format, with the meshes stored on its faces unless <see cref="BrepWriteOptions.WithTriangles"/> is false.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="ArgumentException">The shape is null.</exception>
    public static Result Write(Shape shape, Stream stream, BrepWriteOptions? options = null)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        if (shape.IsDefault)
        {
            throw new KernelArgumentException("The shape is null.", nameof(shape));
        }

        options ??= BrepWriteOptions.Default;
        // A mesh-only face is nothing but its triangles: written without them it would be a face of nothing, quietly
        if (!options.WithTriangles && Kerf.Meshing.MeshParts.Of(shape).HasMesh)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed,
                "The shape holds a mesh (faces of triangles with no surface), which BREP written without triangles (BrepWriteOptions.WithTriangles false) would lose: write it with them, or make it a solid first (TriangleMesh.ToSolid, Operations.MeshToSolid)."));
        }

        if (options.Binary)
        {
            BinTools.Write(shape, stream, options.WithTriangles, options.WithNormals, BinaryFormatVersion.FormatVersion_CURRENT);
            return Result.Success();
        }

        var writer = new StringWriter(System.Globalization.CultureInfo.InvariantCulture) { NewLine = "\n" };
        BrepTools.Write(shape, writer, options.WithTriangles, options.WithNormals, FormatVersion.FormatVersion_CURRENT);
        stream.Write(Encoding.Latin1.GetBytes(writer.ToString()));
        return Result.Success();
    }
}
