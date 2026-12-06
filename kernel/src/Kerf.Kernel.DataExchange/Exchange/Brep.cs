// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Engine.Exchange.Brep;
using Kerf.Engine.Exchange.Brep.Binary;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;

namespace Kerf.Exchange;

/// <summary>BREP, OCCT's own format of shapes: text or binary (OCCT's BRepTools and BinTools).</summary>
public static class Brep
{
    // The binary format's first line after a line end (BinTools_ShapeSet), which text's never is
    private static ReadOnlySpan<byte> BinaryHeader => "Open CASCADE Topology V"u8;

    // The types whose placements HasScale checks
    private static readonly ShapeType[] ScaleTypes = [ShapeType.Vertex, ShapeType.Edge, ShapeType.Face, ShapeType.Solid];

    /// <summary>
    /// The shape of BREP data, text or binary (recognised by its first line), within <see cref="ReadLimits.MaxBytes"/>.
    /// The shape keeps any meshes stored with it; the public API reads them only through <see cref="Brep.Write"/>.
    /// </summary>
    /// <remarks>
    /// The read is bounded by what the data makes it do, not only by its size (decisions 5100 to 5104): the items its
    /// table of placements makes (<see cref="ReadLimits.MaxPlacementItems"/>); the steps of its walks where shapes are
    /// listed many times over, of each edge's curves and of version-1 faces (<see cref="ReadLimits.MaxWalkSteps"/>);
    /// and, where the root's placement has a scale, the sub-shapes of the copy that makes it part of the geometry
    /// (<see cref="ReadLimits.MaxExpandedShapes"/>). Each is counted before the work, and past its limit the data is
    /// refused with <c>exchange.limit-exceeded</c>, its <c>count</c> and <c>limit</c>. Cancellation is heard throughout.
    /// A placement that isn't rigid (a shear, or a scale that differs along its axes), which OCCT squares up without a
    /// word, is refused with <c>exchange.malformed</c> and the placement's number as <c>placement</c> (decision 5105); a
    /// turn written to ten or more significant digits is read as the turn, at the root and below it, and a uniform scale
    /// within 1e-9 of one, which can't be told from such a turn, is read as the turn too. Each item of a placement
    /// composed in the walks is counted by its power's bits, and a placement whose items' powers would pass the
    /// 2,147,483,647 an item holds, which OCCT wraps without a word, is <c>exchange.malformed</c> with the <c>power</c>
    /// (decision 5106).
    /// </remarks>
    /// <returns>
    /// The shape, or a failure: <c>exchange.malformed</c>, <c>exchange.limit-exceeded</c>; <c>engine.fault</c> for a fault
    /// of the reader's own.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<Shape> Read(Stream stream, ReadLimits? limits = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        limits ??= ReadLimits.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        // What the data may make the read do, counted before it is done (decisions 5100 to 5102)
        using OperationContext.Scope budgetScope = BrepReadBudget.Enter(limits.MaxPlacementItems, limits.MaxWalkSteps);
        BrepReadBudget budget = BrepReadBudget.Current!;
        // The engine's own guards on a shape refuse the read with its limit, as STEP's do (decisions 7008, 5104)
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

            cancellationToken.ThrowIfCancellationRequested();
            if (shape.IsNull)
            {
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeTree.Malformed, "The BREP data holds no shape."));
            }

            // Kerf (unit 15E17, decision 2452): a shape's placement with a scale, which the kernel's operations don't hold
            // under, is made part of the geometry where it is the root's own; anywhere below, the data is refused. The
            // check walks every sub-shape at every place it is used, so it is counted first (decision 5101)
            Shape inner = shape.Located(new Placement());
            (long steps, long uses) = budget.ExplorationSteps(inner, ScaleTypes);
            budget.ChargeWalk(steps, BrepReadBudget.ScaleWalk);
            // The copy that makes a root's scale part of the geometry holds each sub-shape at every place it is used, as a
            // STEP read's scaled copies do: counted with the check's steps, so refused before the check is walked (decision 5102)
            double scale = shape.Placement.Transformation.ScaleFactor;
            bool scaled = Math.Abs(Math.Abs(scale) - 1.0) > Placement.ScalePrec();
            if (!(double.IsNormal(scale) && double.IsNormal(scale * scale * scale)))
            {
                // A scale no entry of the table may hold (decision 5105's test of its determinant), made by composing
                // scaling placements, as a large power or a product of entries each scaled by 1e-60 does: zero would fold
                // the shape to a point without a word (decision 5106)
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeTree.Malformed, FormattableString.Invariant(
                    $"The BREP data places its shape with a scale of {scale:G3}, past what Kerf can compute (made by composing scaling placements, as a large power or a product of tiny scales does), which would make the shape a point or fill all space. The data is refused as malformed.")));
            }

            if (scaled && uses > limits.MaxExpandedShapes)
            {
                return Result<Shape>.Failure(Diagnostic.Error(ExchangeTree.LimitExceeded, FormattableString.Invariant(
                        $"The BREP data places its shape with a scale of {scale:G}, which Kerf makes part of the geometry by a copy holding {uses} sub-shapes, each at every place the shape uses it, more than the limit of {limits.MaxExpandedShapes} (ReadLimits.MaxExpandedShapes). Data this small that needs so large a copy may be made to fill memory; a real shape this large can be read with a higher limit, or scaled after it is read unscaled."))
                    .WithValue("count", uses).WithValue(DiagnosticValue.Limit, limits.MaxExpandedShapes));
            }

            if (ScaleBelow(inner) is { } below)
            {
                // A scale this near one may be a turn written short, and the words say so (decision 5105, review 2's N1): its
                // table's entries within RigidTolerance of a turn were squared up as they were read, so it is a real scale
                // or a turn whose columns' lengths stray together, which rounding seldom does
                double off = Math.Abs(Math.Abs(below) - 1.0);
                string message = off <= ShortTurn
                    ? FormattableString.Invariant($"The BREP data places a shape inside it with a scale of {below:R}, {off:G3} from one, which Kerf doesn't take below the root, so the data is refused: scale its geometry instead. A scale this near one may also be a turn written to fewer than ten significant digits whose columns' lengths all stray from one by more than the {BrepReadBudget.RigidTolerance:G} Kerf squares up (OCCT writes fifteen digits); Kerf can't tell the two apart.")
                    : double.IsFinite(below)
                    ? FormattableString.Invariant($"The BREP data places a shape inside it with a scale of {below:G6}, which Kerf doesn't take: scale its geometry instead.")
                    : "The BREP data places a shape inside it with a scale past what a number holds (made by composing scaling placements, as a large power or a product of tiny scales does), which Kerf doesn't take, and which no geometry could.";
                Diagnostic refused = Diagnostic.Error(ExchangeTree.Malformed, message);
                // a value is a finite number: a scale that isn't is said in the words alone
                return Result<Shape>.Failure(double.IsFinite(below) ? refused.WithValue("scale", below) : refused);
            }

            if (shape.Placement.IsIdentity)
            {
                return shape;
            }

            if (scaled)
            {
                try
                {
                    return global::Kerf.Engine.Construction.Api.Transform.Placed(inner, shape.Placement);
                }
                catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
                {
                    // A scale so large or small that the geometry can't take it, which threw (decision 5104)
                    cancellationToken.ThrowIfCancellationRequested();
                    return Result<Shape>.Failure(Diagnostic.Error(ExchangeTree.Malformed, FormattableString.Invariant(
                        $"The BREP data places its shape with a scale of {scale:G}, which Kerf couldn't make part of its geometry: its numbers would pass what the geometry can hold. A scale this far from one is likely damaged data.")));
                }
            }

            return global::Kerf.Engine.Construction.Api.Transform.Placed(inner, shape.Placement);
        }
        catch (ReadLimitExceededException e)
        {
            cancellationToken.ThrowIfCancellationRequested();
            return Result<Shape>.Failure(Diagnostic.Error(ExchangeTree.LimitExceeded, e.Message)
                .WithValue("count", e.Count).WithValue(DiagnosticValue.Limit, e.Limit));
        }
        catch (BrepDataRefusedException e)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Diagnostic refused = Diagnostic.Error(ExchangeTree.Malformed, e.Message).WithValue("placement", e.Placement);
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
            // An item composed in the read's walks, its own or the engine's, to a power past what it holds (decision 5106)
            cancellationToken.ThrowIfCancellationRequested();
            return Result<Shape>.Failure(Diagnostic.Error(ExchangeTree.Malformed, FormattableString.Invariant(
                    $"The BREP data's placements compose an item to the power {overflow.Power}, past the {int.MaxValue} either way that an item holds (as in OCCT, 32 bits): a datum meets itself, from one level of the shape to the next, so many times over that the power can't be held. OCCT would wrap it without a word, placing the shapes as the data doesn't say; no writer writes such data, so it is refused as malformed."))
                .WithValue("power", overflow.Power));
        }
        catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
        {
            cancellationToken.ThrowIfCancellationRequested();
            return Result<Shape>.Failure(ExchangeTree.BadData(e, "BREP"));
        }
        catch (Exception e) when (Diagnostic.IsKernelBug(e))
        {
            // A fault of the reader's own, met on data that is likely damaged: said with the fault's code, never thrown
            // (decisions 7005, 5104)
            cancellationToken.ThrowIfCancellationRequested();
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

    // The scale of a placement within which a scale below the root may be a turn written short: a turn written to six
    // digits strays by about 5e-7
    private const double ShortTurn = 1e-6;

    // The scale of the first shape in the shape placed with one, or null. Its explorers hear the cancellation, as does
    // the loop over what they find, every 256 steps: a step may compose a placement of a thousand items (decision 5103)
    private static double? ScaleBelow(in Shape shape)
    {
        int found = 0;
        foreach (ShapeType type in ScaleTypes)
        {
            for (var exp = new Explorer(shape, type, ShapeType.Shape, hearCancel: true); exp.More(); exp.Next())
            {
                if ((++found & 0xFF) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                double scale = exp.Current().Placement.Transformation.ScaleFactor;
                if (Math.Abs(Math.Abs(scale) - 1.0) > 1e-14)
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
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        limits ??= ReadLimits.Default;
        return MemorySpool.ReadThenAsync(stream, limits.MaxBytes, data => Read(data, limits, cancellationToken), cancellationToken);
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
        if (shape.IsNull)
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
        if (shape.IsNull)
        {
            throw new KernelArgumentException("The shape is null.", nameof(shape));
        }

        options ??= BrepWriteOptions.Default;
        // A mesh-only face is nothing but its triangles: written without them it would be a face of nothing, quietly
        if (!options.WithTriangles && Kerf.Meshing.MeshParts.Of(shape).HasMesh)
        {
            return Result.Failure(Diagnostic.Error(ExchangeTree.WriteFailed,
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
