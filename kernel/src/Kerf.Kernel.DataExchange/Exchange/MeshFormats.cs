// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using Kerf.Engine.Exchange.Gltf;
using Kerf.Engine.Exchange.Mesh;
using Kerf.Engine.Exchange.Obj;
using Kerf.Engine.Exchange.Stl;
using Kerf.Engine.Exchange.ThreeMf;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using EngineReadOptions = Kerf.Engine.Exchange.Gltf.ReadOptions;
using EngineTreeReader = Kerf.Engine.Exchange.Gltf.TreeReader;
using Triangle = Kerf.Meshing.MeshTriangle;

namespace Kerf.Exchange;

/// <summary>
/// STL: meshes read (OCCT's RWStl) and written (Kerf's own writer, decision 2704), as <see cref="TriangleMesh"/>es
/// (decision 2812).
/// </summary>
public static class Stl
{
    /// <summary>The largest coordinate an STL may hold, in its own unit: 1e9, a thousand kilometres in millimetres (decision 2708).</summary>
    public const double MaxCoordinate = Kerf.Engine.Exchange.Stl.Reader.MaxCoordinate;

    /// <summary>
    /// The mesh of STL data, binary or ASCII, its coincident corners merged (a point for each set of equal numbers),
    /// scaled from <see cref="StlReadOptions.Unit"/> to millimetres, within the limits (bytes, triangles): its points in
    /// the order first met, and its triangles in the data's order.
    /// </summary>
    /// <remarks>
    /// Data is binary when its length is 84 bytes and 50 for each triangle its header counts (decision 2708); otherwise
    /// it is judged by its first bytes, as OCCT judges it. A corner that isn't a finite number (NaN, an infinity, or text
    /// such as <c>1e999</c> past a double) is refused, never read as a point, and so is one past
    /// <see cref="MaxCoordinate"/>. Text is read line by line, and a line that isn't what STL has there is refused, naming
    /// it (decision 2813): a vertex line must be <c>vertex</c> and three numbers, so a word, a decimal comma (<c>1,5</c>)
    /// or a line cut short fails, where OCCT kept the triangles before it and reported success. Blank lines between facets
    /// are passed over.
    /// </remarks>
    /// <returns>The mesh, with <see cref="ExchangeDiagnostics.TrianglesDropped"/> for triangles with two corners at one point and
    /// <see cref="ExchangeDiagnostics.Unterminated"/> for text without its <c>endsolid</c>; or a failure: <c>exchange.malformed</c> for data
    /// holding no triangles or past the limits, for a line of text that can't be read (its <c>line</c> value, from 1) and
    /// for binary data that ends before the triangles its header counts (its <c>triangle</c> value, the first missing);
    /// <see cref="ExchangeDiagnostics.NotFinite"/> for a corner that isn't a finite number, and <see cref="ExchangeDiagnostics.OutOfRange"/> for one past
    /// <see cref="MaxCoordinate"/>, each with its <c>triangle</c> value, the first such triangle (from 1).</returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<TriangleMesh> Read(Stream stream, StlReadOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= StlReadOptions.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var limits = new StlReadLimits
        {
            MaxBytes = options.Limits.MaxBytes,
            MaxTriangles = (int)Math.Min(options.Limits.MaxTriangles, int.MaxValue),
        };
        Triangulation? mesh;
        Kerf.Engine.Exchange.Stl.Reader reader;
        try
        {
            mesh = RWStl.ReadFile(stream, out reader, Math.PI / 2.0, new ProgressIndicator(cancellationToken).Start(), limits);
        }
        catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<TriangleMesh>.Failure(ExchangeTree.BadData(e, "STL"));
        }

        Cancellation.ThrowIfRequested(cancellationToken);
        if (reader.NotFinite() is >= 0 and long notFinite)
        {
            return Result<TriangleMesh>.Failure(Diagnostic.Error(ExchangeDiagnostics.NotFinite, FormattableString.Invariant(
                $"The STL data's triangle {notFinite} has a corner that isn't a finite number, so it can't be read.")).WithValue("triangle", notFinite));
        }

        if (reader.OutOfRange() is >= 0 and long outOfRange)
        {
            return Result<TriangleMesh>.Failure(Diagnostic.Error(ExchangeDiagnostics.OutOfRange, FormattableString.Invariant(
                $"The STL data's triangle {outOfRange} has a corner further than {MaxCoordinate:G} from the origin, which no model is: the data is damaged, or isn't the STL it looks like."))
                .WithValue("triangle", outOfRange).WithValue(DiagnosticValue.Limit, MaxCoordinate));
        }

        if (reader.Fault() is { } fault)
        {
            // Kerf (decision 2813): none of the data is given, as the triangles before the fault are not the file's
            Diagnostic error = reader.FaultLine() is > 0 and long line
                ? Diagnostic.Error(ExchangeDiagnostics.Malformed, FormattableString.Invariant($"The STL text can't be read at line {line}: {fault}.")).WithValue("line", line)
                : Diagnostic.Error(ExchangeDiagnostics.Malformed, FormattableString.Invariant($"The STL data can't be read: {fault}.")).WithValue("triangle", reader.FaultTriangle());
            return Result<TriangleMesh>.Failure(error);
        }

        if (reader.FirstCount() == 0 && reader.TrailingBytes() >= 50)
        {
            // A header counting none over data that holds triangles: the count is wrong, and the data can't be trusted
            return Result<TriangleMesh>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, FormattableString.Invariant(
                $"The binary STL's header counts no triangles, but {reader.TrailingBytes()} bytes follow it ({reader.TrailingBytes() / 50} triangles' worth): its count is wrong, so it can't be read."))
                .WithValue("bytes", reader.TrailingBytes()));
        }

        if (mesh is null || mesh.TriangleCount == 0)
        {
            return Result<TriangleMesh>.Failure(reader.DroppedCount() > 0
                ? Diagnostic.Error(ExchangeDiagnostics.Malformed, reader.DroppedCount() == 1
                        ? "The STL data's one triangle has two corners at one point, so it has no area and there is no triangle to read."
                        : FormattableString.Invariant($"Every one of the STL data's {reader.DroppedCount()} triangles has two corners at one point, so none has an area and there is no triangle to read.")).WithValue("count", reader.DroppedCount())
                : reader.LimitExceeded()
                    ? Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, "The STL data is larger than the limits (bytes or triangles).")
                    : Diagnostic.Error(ExchangeDiagnostics.Malformed, "The STL data holds no triangles."));
        }

        var warnings = new List<Diagnostic>();
        if (reader.DroppedCount() is > 0 and long dropped)
        {
            warnings.Add(TriangleMesh.DroppedWarning("the STL data's ", reader.DroppedTriangles(), dropped));
        }

        if (reader.TrailingBytes() is > 0 and long trailing)
        {
            string worth = trailing % 50 == 0 ? FormattableString.Invariant($" ({trailing / 50} {(trailing == 50 ? "triangle's" : "triangles'")} worth: its header's count may be short)") : "";
            warnings.Add(Diagnostic.Warning(ExchangeDiagnostics.TrailingData, FormattableString.Invariant(
                $"The binary STL data has {trailing} bytes after the {reader.FirstCount()} triangles its header counts{worth}; they aren't read.")).WithValue("bytes", trailing));
        }

        if (reader.UnterminatedLine() is > 0 and long last)
        {
            warnings.Add(Diagnostic.Warning(ExchangeDiagnostics.Unterminated, FormattableString.Invariant(
                $"The STL text ends at line {last} without \"endsolid\": its facets are read, but it may have been cut short, its last triangles missing.")).WithValue("line", last));
        }

        // The reader's nodes, from 1, scaled to millimetres; its triangles, from 1, as indices from 0
        double scale = options.Unit.MillimetersPerUnit();
        var positions = new double[3 * mesh.NodeCount];
        for (int i = 0; i < mesh.NodeCount; i++)
        {
            Point3D p = mesh.Node(i + 1);
            (positions[3 * i], positions[3 * i + 1], positions[3 * i + 2]) = scale == 1.0 ? (p.X, p.Y, p.Z) : (p.X * scale, p.Y * scale, p.Z * scale);
        }

        var corners = new int[3 * mesh.TriangleCount];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            mesh.Triangle(t + 1).Get(out int a, out int b, out int c);
            (corners[3 * t], corners[3 * t + 1], corners[3 * t + 2]) = (a - 1, b - 1, c - 1);
        }

        // STL holds its corners in single precision, text and binary alike, which the planar tolerance allows for
        return Result<TriangleMesh>.Success(TriangleMesh.Taking(positions, corners, singlePrecision: true), [.. warnings]);
    }

    /// <summary>
    /// <see cref="Read"/> with its input read asynchronously: the stream's bytes are read into memory without blocking a
    /// thread (up to <see cref="ReadLimits.MaxBytes"/> and one more, so data past the limit is refused as the synchronous
    /// form refuses it), then parsed synchronously, on the thread the read finished on. The same result as the
    /// synchronous form.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result<TriangleMesh>> ReadAsync(Stream stream, StlReadOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= StlReadOptions.Default;
        return MemorySpool.ReadThenAsync(stream, options.Limits.MaxBytes, data => Read(data, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Write(TriangleMesh, Stream, StlWriteOptions?, CancellationToken)"/> with its output written asynchronously:
    /// the STL is built in memory, synchronously, on the caller's thread, then written to the stream without blocking a
    /// thread, and the stream flushed. The same bytes as the synchronous form; nothing is written on a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(TriangleMesh mesh, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(mesh);
        KernelArgumentNullException.ThrowIfNull(stream);
        return MemorySpool.WriteThenAsync(stream, data => Write(mesh, data, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Write(ModelNode, Stream, StlWriteOptions?, CancellationToken)"/> with its output written asynchronously,
    /// as the mesh form. The same bytes as the synchronous form; nothing is written on a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(ModelNode model, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        return MemorySpool.WriteThenAsync(stream, data => Write(model, data, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// Writes a mesh as STL, binary or ASCII with LF line ends: its triangles in its order, each corner its point, so
    /// triangles meeting at a point hold the same numbers there and a mesh closed by its points' indices is closed by
    /// their values (decisions 2704, 2812). Each point is written in single precision, as STL holds it, and each facet's
    /// normal is worked out from its corners as written. A shape's mesh is written as <see cref="ShapeMesh.ToTriangleMesh"/>
    /// gives it. The mark is <see cref="StlWriteOptions.Producer"/>.
    /// </summary>
    /// <returns>Success, with the warning <see cref="ExchangeDiagnostics.PrecisionLost"/> for a mesh whose points single
    /// precision moves by more than 1e-4 of the size of its largest piece.</returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(TriangleMesh mesh, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(mesh);
        KernelArgumentNullException.ThrowIfNull(stream);
        cancellationToken = Cancellation.Effective(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        return WriteBodies([(mesh, null, null)], stream, options ?? StlWriteOptions.Default, [], cancellationToken);
    }

    /// <summary>
    /// Writes a model as STL: every part's triangles in one list, as STL has no parts or names, each placed where the model
    /// has it. A part's shape is meshed to <see cref="StlWriteOptions.LinearDeflection"/> and <see cref="StlWriteOptions.AngularDeflection"/>
    /// (as drawn, its own placement applied last: decision 2704); a part's mesh is written as it is, placed by its
    /// assemblies once, in double precision. Colours aren't written (STL's are not standard).
    /// </summary>
    /// <returns>Success, with the meshes' warnings (<c>mesh.deflection-exceeded</c>, <c>mesh.faces-not-meshed</c>, <c>mesh.volume-short</c>)
    /// and <see cref="ExchangeDiagnostics.PrecisionLost"/> for a part so far from the origin that single precision moves its points by more
    /// than its mesh's tolerance; or a part's meshing failure; or a failure (<c>exchange.write-failed</c>) for a model without triangles.</returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(ModelNode model, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        ExpectedFailures.Watched(() => WriteWatched(model, stream, options, cancellationToken));

    private static Result WriteWatched(ModelNode model, Stream stream, StlWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= StlWriteOptions.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var bodies = new List<(TriangleMesh Mesh, double? Tolerance, string? Name)>();
        var warnings = new List<Diagnostic>();
        Diagnostic? failure = Collect(model, new Placement(), WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection?.Radians), bodies, warnings, cancellationToken);
        return failure is not null ? Result.Failure(failure, [.. warnings]) : WriteBodies(bodies, stream, options, warnings, cancellationToken);
    }

    // The parts of a model as meshes, each with the placement its assemblies give it (null for none)
    private static Diagnostic? Collect(ModelNode node, Placement placement, MeshOptions mesh, List<(TriangleMesh Mesh, double? Tolerance, string? Name)> bodies,
                                       List<Diagnostic> warnings, CancellationToken cancellationToken)
    {
        Cancellation.ThrowIfRequested(cancellationToken);
        if (node.Shape is { } shape)
        {
            // The assemblies' placement made the shape's own, so the mesher applies the two as one, last
            Shape placed = placement.IsIdentity ? shape : global::Kerf.Engine.Construction.Api.Transform.Placed(shape, placement);
            Result<ShapeMesh> meshed = Mesher.Mesh(placed, mesh, null, cancellationToken);
            warnings.AddRange(meshed.Diagnostics.Where(d => !d.IsError).Select(d => Named(d, node.Name)));
            if (!meshed.TryGetValue(out ShapeMesh? value))
            {
                return Named(meshed.Error!, node.Name);
            }

            // A shape with no faces (a wire) adds nothing, and says so (decision 2743)
            if (value.ToTriangleMesh() is { } triangles)
            {
                bodies.Add((triangles, mesh.LinearDeflection, node.Name));
                // Faces that enclose nothing, by the topology and then by the mesh as written (decision 3670)
                if (OpenFaces.Candidates(placed) is { Count: > 0 } open && OpenFaces.MeshOpen(triangles) && OpenFaces.Warning(open, node.Name) is { } warning)
                {
                    warnings.Add(warning);
                }
            }
            else if (ExchangeTree.NothingWritten(placed, node.Name) is { } nothing)
            {
                warnings.Add(nothing);
            }

            return null;
        }

        if (node.Mesh is { } part)
        {
            bodies.Add((placement.IsIdentity ? part : part.Placed(placement.Transform), null, node.Name));
            return null;
        }

        Placement inner = placement * node.Placement;
        foreach (ModelNode child in node.Children)
        {
            if (Collect(child, inner, mesh, bodies, warnings, cancellationToken) is { } failure)
            {
                return failure;
            }
        }

        return null;
    }

    // A face not meshed, or none, said of the part it is in, as the other mesh writers say it (decision 2742): STL has no
    // parts, so the message is the only place a part's name reaches
    private static Diagnostic Named(Diagnostic d, string? name) =>
        name is not null && (d.Code == MeshDiagnostics.FacesNotMeshed || d.Code == MeshDiagnostics.Failed || d.Code == MeshDiagnostics.VolumeShort) ? d with { Message = $"In {name}: {d.Message}" } : d;

    // The STL of the meshes, all in one list of facets
    private static Result WriteBodies(IReadOnlyList<(TriangleMesh Mesh, double? Tolerance, string? Name)> bodies, Stream stream, StlWriteOptions options,
                                      List<Diagnostic> warnings, CancellationToken cancellationToken)
    {
        var facets = new List<(float[] Points, Triangle[] Triangles)>(bodies.Count);
        long count = 0;
        foreach ((TriangleMesh mesh, double? tolerance, string? name) in bodies)
        {
            if (ExchangeTree.OutOfRange(mesh, 1.0, "STL", null) is { } outOfRange)
            {
                return Result.Failure(outOfRange, [.. warnings]);
            }

            if (SinglePrecision.Lost(mesh.PointPositions.Span, mesh.Triangles.Span, tolerance, "STL", name) is { } lost)
            {
                warnings.Add(lost);
            }

            facets.Add((Single(mesh), Triangles(mesh)));
            count += facets[^1].Triangles.Length;
            Cancellation.ThrowIfRequested(cancellationToken);
        }

        if (count == 0)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, "The mesh has no triangles to write as STL."), [.. warnings]);
        }

        if (count > uint.MaxValue)
        {
            return Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, $"The mesh has {count} triangles, more than an STL can count."), [.. warnings]);
        }

        byte[] data = options.Ascii ? StlText(facets, WriteTolerances.Mark(options.Producer), cancellationToken) : StlBinary(facets, (uint)count, WriteTolerances.Mark(options.Producer), cancellationToken);
        stream.Write(data);
        return Result.Success([.. warnings]);
    }

    // A mesh's points in single precision, as STL holds them
    private static float[] Single(TriangleMesh mesh)
    {
        ReadOnlySpan<double> positions = mesh.PointPositions.Span;
        var single = new float[positions.Length];
        for (int i = 0; i < single.Length; i++)
        {
            single[i] = (float)positions[i];
        }

        return single;
    }

    private static Triangle[] Triangles(TriangleMesh mesh)
    {
        ReadOnlySpan<int> corners = mesh.Triangles.Span;
        var triangles = new Triangle[corners.Length / 3];
        for (int i = 0; i < triangles.Length; i++)
        {
            triangles[i] = new Triangle(corners[3 * i], corners[3 * i + 1], corners[3 * i + 2]);
        }

        return triangles;
    }

    // A facet's unit normal from its corners' order, counter-clockwise seen from outside; zero for a facet of no area
    private static (float X, float Y, float Z) Normal(float[] p, Triangle t)
    {
        int a = 3 * t.A, b = 3 * t.B, c = 3 * t.C;
        double ux = p[b] - (double)p[a], uy = p[b + 1] - (double)p[a + 1], uz = p[b + 2] - (double)p[a + 2];
        double vx = p[c] - (double)p[a], vy = p[c + 1] - (double)p[a + 1], vz = p[c + 2] - (double)p[a + 2];
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        double length = Math.Sqrt(nx * nx + ny * ny + nz * nz);
        return length > 0 ? ((float)(nx / length), (float)(ny / length), (float)(nz / length)) : (0f, 0f, 0f);
    }

    // Binary STL: an 80-byte header holding the mark (zeros after it), the count, and 50 bytes a facet
    private static byte[] StlBinary(List<(float[] Points, Triangle[] Triangles)> facets, uint count, string? producer, CancellationToken cancellationToken)
    {
        var data = new byte[84 + 50L * count];
        if (producer is not null)
        {
            Encoding.ASCII.GetBytes(producer).CopyTo(data, 0);
        }

        BinaryPrimitives.WriteUInt32LittleEndian(data.AsSpan(80), count);
        long at = 84;
        foreach ((float[] p, Triangle[] triangles) in facets)
        {
            foreach (Triangle t in triangles)
            {
                Span<byte> facet = data.AsSpan((int)at, 50);
                (float nx, float ny, float nz) = Normal(p, t);
                BinaryPrimitives.WriteSingleLittleEndian(facet, nx);
                BinaryPrimitives.WriteSingleLittleEndian(facet[4..], ny);
                BinaryPrimitives.WriteSingleLittleEndian(facet[8..], nz);
                int k = 12;
                foreach (int corner in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                {
                    BinaryPrimitives.WriteSingleLittleEndian(facet[k..], p[3 * corner]);
                    BinaryPrimitives.WriteSingleLittleEndian(facet[(k + 4)..], p[3 * corner + 1]);
                    BinaryPrimitives.WriteSingleLittleEndian(facet[(k + 8)..], p[3 * corner + 2]);
                    k += 12;
                }

                at += 50; // the last two bytes, the attribute count, stay 0
            }

            Cancellation.ThrowIfRequested(cancellationToken);
        }

        return data;
    }

    // ASCII STL, each number the shortest that reads back as the same single, LF line ends
    private static byte[] StlText(List<(float[] Points, Triangle[] Triangles)> facets, string? producer, CancellationToken cancellationToken)
    {
        string name = producer ?? "";
        var text = new StringBuilder("solid ").Append(name).Append('\n');
        foreach ((float[] p, Triangle[] triangles) in facets)
        {
            foreach (Triangle t in triangles)
            {
                (float nx, float ny, float nz) = Normal(p, t);
                text.Append(" facet normal ").Append(Number(nx)).Append(' ').Append(Number(ny)).Append(' ').Append(Number(nz)).Append("\n  outer loop\n");
                foreach (int corner in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                {
                    text.Append("   vertex ").Append(Number(p[3 * corner])).Append(' ').Append(Number(p[3 * corner + 1])).Append(' ')
                        .Append(Number(p[3 * corner + 2])).Append('\n');
                }

                text.Append("  endloop\n endfacet\n");
            }

            Cancellation.ThrowIfRequested(cancellationToken);
        }

        text.Append("endsolid ").Append(name).Append('\n');
        return Encoding.ASCII.GetBytes(text.ToString());
    }

    private static string Number(float value) => value.ToString("R", CultureInfo.InvariantCulture);
}

/// <summary>glTF 2.0: models read (as meshes) and written (Kerf's RWGltf tree reader and writer).</summary>
public static class Gltf
{
    // The placeholder URI of a buffer embedded afterwards, in a glTF written to one stream
    private const string EmbeddedBuffer = "kerf-embedded-buffer.bin";

    /// <summary>
    /// The model of glTF 2.0 data (<c>.glb</c>, or <c>.gltf</c> with its buffers embedded), Y up turned Z up, in
    /// <see cref="GltfReadOptions.Unit"/>, within the limits (bytes, nodes, depth, triangles): each part a mesh (its
    /// primitives' triangles in one <see cref="TriangleMesh"/>, placed), with its name and colour; a scene of several parts
    /// or a node hierarchy an assembly. A mesh with no triangles (points or lines) is an assembly of nothing.
    /// </summary>
    /// <returns>The model, with warnings: <see cref="ExchangeDiagnostics.PrimitiveSkipped"/> for a primitive of points or lines, or without
    /// positions, which isn't read; <see cref="ExchangeDiagnostics.ContentSkipped"/> for copies, skins, morph targets, hiding and unknown
    /// extensions, which aren't read; <see cref="ExchangeDiagnostics.ExtensionIgnored"/> for a required extension of the looks only;
    /// <see cref="ExchangeDiagnostics.TrianglesDropped"/> where a mesh has triangles with two corners at one point, which are left out. Or
    /// a failure (<c>exchange.malformed</c>).</returns>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<ModelNode> Read(Stream stream, GltfReadOptions? options = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        InexactFits.Watched(() => ReadWatched(stream, options, cancellationToken));

    private static Result<ModelNode> ReadWatched(Stream stream, GltfReadOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= GltfReadOptions.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var engineOptions = new EngineReadOptions
        {
            OutputLengthUnit = options.Unit.MillimetersPerUnit() / 1000.0,
            Limits = GltfReadLimits.Default with
            {
                MaxBytes = options.Limits.MaxBytes,
                MaxNodes = options.Limits.MaxNodes,
                MaxDepth = options.Limits.MaxDepth,
                MaxTriangles = options.Limits.MaxTriangles,
            },
        };
        var reader = new EngineTreeReader(engineOptions);
        Engine.Exchange.Documents.Tree? tree;
        try
        {
            tree = reader.Read(stream, null, new ProgressIndicator(cancellationToken).Start());
        }
        catch (Exception e) when (e is not OperationCanceledException && ExchangeTree.IsBadData(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<ModelNode>.Failure(ExchangeTree.BadData(e, "glTF"));
        }

        Cancellation.ThrowIfRequested(cancellationToken);
        if (tree is null)
        {
            return Result<ModelNode>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, $"The glTF data couldn't be read: {reader.Error}"));
        }

        try
        {
            var warnings = new List<Diagnostic>();
            foreach ((string code, string message, int mesh, int primitive) in reader.Warnings)
            {
                Diagnostic warning = Diagnostic.Warning(new DiagnosticCode(code), message);
                warnings.Add(mesh < 0 ? warning : warning.WithValue("mesh", mesh).WithValue("primitive", primitive));
            }

            warnings.AddRange(reader.Skips.Select(s => Diagnostic.Warning(ExchangeDiagnostics.ContentSkipped, s.Message).WithValue("count", s.Count)));

            return ExchangeTree.FromTree(tree, productNames: false, meshes: true, warnings) is { } model
                ? Result<ModelNode>.Success(model, [.. warnings])
                : Result<ModelNode>.Failure(Diagnostic.Error(ExchangeDiagnostics.Malformed, "The glTF data holds no mesh."));
        }
        catch (InvalidDataException e)
        {
            return Result<ModelNode>.Failure(ExchangeTree.BadData(e, "glTF"));
        }
    }

    /// <summary>
    /// Writes a model as glTF 2.0: binary (<c>.glb</c>) or JSON with its buffer embedded; Z up turned Y up, and the unit
    /// into metres, as glTF wants; a material per colour; a node per assembly child, named by its name. The parts'
    /// shapes are meshed to <see cref="GltfWriteOptions.LinearDeflection"/> and <see cref="GltfWriteOptions.AngularDeflection"/>, as drawn
    /// (decision 2704); meshes are written as they are.
    /// </summary>
    /// <returns>Success, with a warning (<c>mesh.deflection-exceeded</c>) for each part meshed further from its surfaces than
    /// the deflection, <c>mesh.faces-not-meshed</c> for each part with faces left without triangles, <c>mesh.volume-short</c>
    /// for each closed solid whose mesh holds noticeably less than it (decision 3095), and
    /// <c>measurement.box-fallback</c> for each part whose box isn't known, so judged by its mesh (decision 2682); and
    /// <see cref="ExchangeDiagnostics.PrecisionLost"/> for a part whose points single precision moves by more than the deflection; or a
    /// failure (<c>exchange.write-failed</c>).</returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(ModelNode model, Stream stream, GltfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= GltfWriteOptions.Default;
        return WriteCore(model, stream, null, null, options, cancellationToken);
    }

    /// <summary>
    /// Writes a model as glTF 2.0 JSON to <paramref name="json"/>, with its buffer in <paramref name="buffer"/>, which
    /// the JSON names <paramref name="bufferUri"/> (a <c>.gltf</c> file and its <c>.bin</c> beside it).
    /// <see cref="GltfWriteOptions.Binary"/> is ignored.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    public static Result Write(ModelNode model, Stream json, Stream buffer, string bufferUri, GltfWriteOptions? options = null,
                               CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(json);
        KernelArgumentNullException.ThrowIfNull(buffer);
        KernelArgumentNullException.ThrowIfNull(bufferUri);
        return WriteCore(model, json, buffer, bufferUri, (options ?? GltfWriteOptions.Default) with { Binary = false }, cancellationToken);
    }

    /// <summary>
    /// <see cref="Read"/> with its input read asynchronously: the stream's bytes are read into memory without blocking a
    /// thread (up to <see cref="ReadLimits.MaxBytes"/> and one more, so data past the limit is refused as the synchronous
    /// form refuses it), then parsed synchronously, on the thread the read finished on. The same result as the
    /// synchronous form.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="stream"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result<ModelNode>> ReadAsync(Stream stream, GltfReadOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        options ??= GltfReadOptions.Default;
        return MemorySpool.ReadThenAsync(stream, options.Limits.MaxBytes, data => Read(data, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Write(ModelNode, Stream, GltfWriteOptions?, CancellationToken)"/> with its output written
    /// asynchronously: the glTF is built in memory, synchronously, on the caller's thread, then written to the stream
    /// without blocking a thread, and the stream flushed. The same bytes as the synchronous form; nothing is written on
    /// a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(ModelNode model, Stream stream, GltfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        return MemorySpool.WriteThenAsync(stream, data => Write(model, data, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Write(ModelNode, Stream, Stream, string, GltfWriteOptions?, CancellationToken)"/> with its output
    /// written asynchronously: the JSON and the buffer are built in memory, synchronously, on the caller's thread, then
    /// written to their streams (the JSON first) without blocking a thread, and each flushed. Nothing is written on a
    /// failure.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(ModelNode model, Stream json, Stream buffer, string bufferUri, GltfWriteOptions? options = null,
                                          CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(json);
        KernelArgumentNullException.ThrowIfNull(buffer);
        KernelArgumentNullException.ThrowIfNull(bufferUri);
        return WriteBoth();

        async Task<Result> WriteBoth()
        {
            CancellationToken effective = Cancellation.Effective(cancellationToken);
            Cancellation.ThrowIfRequested(effective);
            using var jsonData = new MemorySpool();
            using var bin = new MemorySpool();
            Result written = Write(model, jsonData, bin, bufferUri, options, cancellationToken);
            if (written.IsFailure)
            {
                return written;
            }

            await jsonData.WriteToAsync(json, effective).ConfigureAwait(false);
            await bin.WriteToAsync(buffer, effective).ConfigureAwait(false);
            return written;
        }
    }

    private static Result WriteCore(ModelNode model, Stream stream, Stream? buffer, string? bufferUri, GltfWriteOptions options,
                                CancellationToken cancellationToken) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        ExpectedFailures.Watched(() => WriteCoreWatched(model, stream, buffer, bufferUri, options, cancellationToken));

    private static Result WriteCoreWatched(ModelNode model, Stream stream, Stream? buffer, string? bufferUri, GltfWriteOptions options,
                                CancellationToken cancellationToken)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var open = new OpenFaces.Asked(warns: false);
        var writer = new GltfTreeWriter(new GltfWriterOptions { InputLengthUnit = options.Unit.MillimetersPerUnit() / 1000.0, Generator = WriteTolerances.Mark(options.Producer), OpenFaces = open.Faces,
            MeshTolerance = options.LinearDeflection ?? WriteTolerances.Tolerance });
        var warnings = new List<Diagnostic>();
        if (ExchangeTree.OutOfRange([model], options.Unit.MillimetersPerUnit() / 1000.0, "glTF", WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection?.Radians), warnings) is { } outOfRange)
        {
            return Result.Failure(outOfRange, [.. warnings]);
        }

        Engine.Exchange.Documents.Tree tree;
        try
        {
            tree = ExchangeTree.ToTree(model, WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection?.Radians), warnings, open);
        }
        catch (Exception e) when (ExchangeTree.IsMeshRefused(e))
        {
            return Result.Failure(ExchangeTree.RefusalOf(e), [.. warnings]);
        }

        var progress = new ProgressIndicator(cancellationToken);
        bool done;
        if (options.Binary ?? true)
        {
            done = writer.WriteGlb(tree, stream, progress.Start());
        }
        else if (buffer is not null)
        {
            done = writer.WriteGltf(tree, stream, buffer, bufferUri!, progress.Start());
        }
        else
        {
            using var json = new MemoryStream();
            using var bin = new MemoryStream();
            done = writer.WriteGltf(tree, json, bin, EmbeddedBuffer, progress.Start());
            if (done)
            {
                string text = Encoding.UTF8.GetString(json.ToArray());
                if (bin.Length > 0)
                {
                    text = text.Replace($"\"{EmbeddedBuffer}\"", "\"data:application/octet-stream;base64,"
                                        + Convert.ToBase64String(bin.GetBuffer(), 0, (int)bin.Length) + "\"", StringComparison.Ordinal);
                }

                stream.Write(Encoding.UTF8.GetBytes(text));
            }
        }

        Cancellation.ThrowIfRequested(cancellationToken);
        warnings.AddRange(writer.Lost);
        return done ? Result.Success([.. warnings]) : Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, "The model couldn't be written as glTF."), [.. warnings]);
    }
}

/// <summary>3MF (3MF Core): models written (Kerf's RW3mf tree writer).</summary>
public static class ThreeMf
{
    /// <summary>
    /// Writes a model as 3MF: a mesh object per part, a components object per assembly, a base material per colour, in
    /// <see cref="ThreeMfWriteOptions.FileUnit"/> (or the shapes' <see cref="ThreeMfWriteOptions.Unit"/>), the model one
    /// build item. A part's shape is meshed to <see cref="ThreeMfWriteOptions.LinearDeflection"/> and
    /// <see cref="ThreeMfWriteOptions.AngularDeflection"/> as drawn, its own placement its item's or component's transform; a part's
    /// mesh is written as it is, at no transform. Every object's triangles share its vertices, so a closed solid's
    /// object is closed (decision 2704). Vertices are written in single precision, without exponents; the objects are
    /// named by their nodes' names; the <c>Application</c> metadata is <see cref="ThreeMfWriteOptions.Producer"/>.
    /// </summary>
    /// <returns>Success, with a warning (<c>mesh.deflection-exceeded</c>) for each part meshed further from its surfaces than
    /// the deflection, <c>mesh.faces-not-meshed</c> for each part with faces left without triangles, <c>mesh.volume-short</c>
    /// for each closed solid whose mesh holds noticeably less than it (decision 3095), and
    /// <c>measurement.box-fallback</c> for each part whose box isn't known, so judged by its mesh (decision 2682); and
    /// <see cref="ExchangeDiagnostics.PrecisionLost"/> for a part whose points single precision moves by more than the deflection; or a
    /// failure (<c>exchange.write-failed</c>).</returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(ModelNode model, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        return Write([model], stream, options, cancellationToken);
    }

    /// <summary>
    /// Writes models as 3MF, each its own build item, so a slicer lists them apart (each can take its own filament or
    /// plate): bodies given as meshes, each named, are each an object at no transform, standing where its points are.
    /// Otherwise as the one model's form.
    /// </summary>
    /// <returns>Success, with the meshes' warnings; or a failure (<c>exchange.write-failed</c>), as the one model's form.</returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="ArgumentException">An item is null, or there are none.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(IReadOnlyList<ModelNode> items, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        ExpectedFailures.Watched(() => WriteWatched(items, stream, options, cancellationToken));

    private static Result WriteWatched(IReadOnlyList<ModelNode> items, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(items);
        KernelArgumentNullException.ThrowIfNull(stream);
        if (items.Count == 0 || items.Any(i => i is null))
        {
            throw new KernelArgumentException(items.Count == 0 ? "There are no items to write." : "An item is null.", nameof(items));
        }

        options ??= ThreeMfWriteOptions.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var writer = new TreeWriter(new WriteOptions
        {
            MeshTolerance = options.LinearDeflection ?? WriteTolerances.Tolerance,
            InputLengthUnit = options.Unit.MillimetersPerUnit() / 1000.0,
            OutputLengthUnit = options.FileUnit is { } file ? file.MillimetersPerUnit() / 1000.0 : null,
            Producer = WriteTolerances.Mark(options.Producer),
        });
        var warnings = new List<Diagnostic>();
        if (ExchangeTree.OutOfRange(items, options.Unit.MillimetersPerUnit() / (options.FileUnit ?? options.Unit).MillimetersPerUnit(), "3MF", WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection?.Radians), warnings) is { } outOfRange)
        {
            return Result.Failure(outOfRange, [.. warnings]);
        }

        Engine.Exchange.Documents.Tree tree;
        try
        {
            tree = ExchangeTree.ToTree(items, WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection?.Radians), warnings, new OpenFaces.Asked(warns: true));
        }
        catch (Exception e) when (ExchangeTree.IsMeshRefused(e))
        {
            return Result.Failure(ExchangeTree.RefusalOf(e), [.. warnings]);
        }

        bool done = writer.Write(tree, stream, new ProgressIndicator(cancellationToken).Start());
        Cancellation.ThrowIfRequested(cancellationToken);
        warnings.AddRange(writer.Lost);
        return done ? Result.Success([.. warnings]) : Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, "The model couldn't be written as 3MF."), [.. warnings]);
    }

    /// <summary>
    /// <see cref="Write(ModelNode, Stream, ThreeMfWriteOptions?, CancellationToken)"/> with its output written
    /// asynchronously: the 3MF is built in memory, synchronously, on the caller's thread, then written to the stream
    /// without blocking a thread, and the stream flushed. The same bytes as the synchronous form; nothing is written on
    /// a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(ModelNode model, Stream stream, ThreeMfWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(stream);
        return MemorySpool.WriteThenAsync(stream, data => Write(model, data, options, cancellationToken), cancellationToken);
    }

    /// <summary>
    /// <see cref="Write(IReadOnlyList{ModelNode}, Stream, ThreeMfWriteOptions?, CancellationToken)"/> with its output
    /// written asynchronously, as the one model's form.
    /// </summary>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(IReadOnlyList<ModelNode> items, Stream stream, ThreeMfWriteOptions? options = null,
                                          CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(items);
        KernelArgumentNullException.ThrowIfNull(stream);
        return MemorySpool.WriteThenAsync(stream, data => Write(items, data, options, cancellationToken), cancellationToken);
    }
}

/// <summary>Wavefront OBJ: models written (Kerf's RWObj tree writer), with their materials.</summary>
public static class Obj
{
    /// <summary>
    /// Writes a model as OBJ to <paramref name="obj"/>, and its materials (one per colour) to <paramref name="materials"/>
    /// if given, which the OBJ names <paramref name="materialsName"/>. The parts' shapes are meshed with
    /// <see cref="ObjWriteOptions.LinearDeflection"/> and <see cref="ObjWriteOptions.AngularDeflection"/>, as drawn (decision 2704).
    /// </summary>
    /// <returns>Success, with a warning (<c>mesh.deflection-exceeded</c>) for each part meshed further from its surfaces than
    /// the deflection, <c>mesh.faces-not-meshed</c> for each part with faces left without triangles, <c>mesh.volume-short</c>
    /// for each closed solid whose mesh holds noticeably less than it (decision 3095), and
    /// <c>measurement.box-fallback</c> for each part whose box isn't known, so judged by its mesh (decision 2682); and
    /// <see cref="ExchangeDiagnostics.PrecisionLost"/> for a part whose points single precision moves by more than the deflection; or a
    /// failure (<c>exchange.write-failed</c>).</returns>
    /// <exception cref="ArgumentNullException"><paramref name="model"/> or <paramref name="obj"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result Write(ModelNode model, Stream obj, Stream? materials = null, string materialsName = "model.mtl",
                               ObjWriteOptions? options = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        ExpectedFailures.Watched(() => WriteWatched(model, obj, materials, materialsName, options, cancellationToken));

    private static Result WriteWatched(ModelNode model, Stream obj, Stream? materials = null, string materialsName = "model.mtl",
                               ObjWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(obj);
        KernelArgumentNullException.ThrowIfNull(materialsName);
        options ??= ObjWriteOptions.Default;
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var writer = new ObjTreeWriter(new ObjWriterOptions { Scale = options.Scale, ZUpToYUp = options.YUp, WriteNormals = options.Normals, Producer = WriteTolerances.Mark(options.Producer) });
        var warnings = new List<Diagnostic>();
        if (ExchangeTree.OutOfRange([model], options.Scale, "OBJ", WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection.Radians), warnings) is { } outOfRange)
        {
            return Result.Failure(outOfRange, [.. warnings]);
        }

        Engine.Exchange.Documents.Tree tree;
        try
        {
            tree = ExchangeTree.ToTree(model, WriteTolerances.Mesh(options.LinearDeflection, options.AngularDeflection.Radians), warnings);
        }
        catch (Exception e) when (ExchangeTree.IsMeshRefused(e))
        {
            // Kerf: OBJ let a mesh past its limit out as the engine's exception (decision 1942)
            return Result.Failure(ExchangeTree.RefusalOf(e), [.. warnings]);
        }

        bool done = writer.Write(tree, obj, materials, materialsName, new ProgressIndicator(cancellationToken).Start());
        Cancellation.ThrowIfRequested(cancellationToken);
        return done ? Result.Success([.. warnings]) : Result.Failure(Diagnostic.Error(ExchangeDiagnostics.WriteFailed, "The model couldn't be written as OBJ."), [.. warnings]);
    }

    /// <summary>
    /// <see cref="Write"/> with its output written asynchronously: the OBJ and its materials are built in memory,
    /// synchronously, on the caller's thread, then written to their streams (the OBJ first) without blocking a thread,
    /// and each flushed. The same bytes as the synchronous form; nothing is written on a failure.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="model"/> or <paramref name="obj"/> is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled (the task is cancelled).</exception>
    public static Task<Result> WriteAsync(ModelNode model, Stream obj, Stream? materials = null, string materialsName = "model.mtl",
                                          ObjWriteOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(model);
        KernelArgumentNullException.ThrowIfNull(obj);
        KernelArgumentNullException.ThrowIfNull(materialsName);
        return WriteBoth();

        async Task<Result> WriteBoth()
        {
            CancellationToken effective = Cancellation.Effective(cancellationToken);
            Cancellation.ThrowIfRequested(effective);
            using var objData = new MemorySpool();
            using MemorySpool? materialsData = materials is null ? null : new MemorySpool();
            Result written = Write(model, objData, materialsData, materialsName, options, cancellationToken);
            if (written.IsFailure)
            {
                return written;
            }

            await objData.WriteToAsync(obj, effective).ConfigureAwait(false);
            if (materialsData is not null)
            {
                await materialsData.WriteToAsync(materials!, effective).ConfigureAwait(false);
            }

            return written;
        }
    }
}
