// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Meshing;

/// <summary>
/// Meshing (docs/api/meshing.md): a shape's faces triangulated and its edges' polylines, as a separate
/// <see cref="ShapeMesh"/>. Also a C# 14 extension member, so <c>Mesher.Mesh(part)</c> and <c>part.Mesh()</c> both work.
/// </summary>
public static class Mesher
{
    /// <summary>
    /// A default deflection, <paramref name="fraction"/> of the shape's size, for a shape whose box may not be known
    /// (decision 2680): of the box's diagonal where it is known, with no warning; where it was measured (decision 2798) or
    /// only an enclosure is known, of its diagonal, with the warning <see cref="MeshDiagnostics.DeflectionEstimated"/> saying which; where no finite box is known, of the diagonal of its
    /// edges' extent, each edge by its tight box (their 3D curves bound where its faces meet, not how far a face bulges
    /// between them; a rational edge's loose box is its control polygon's, which may be far larger), with that warning, which
    /// also says how many edges have no finite box and were left out (an infinite line beside a part); and where no edge has
    /// a finite box with an extent, a failure with <see cref="MeshDiagnostics.DeflectionUnknown"/>. Never a figure of the whole space: the
    /// defaults took a thousandth of 3.5e100 from a damaged face's box, and meshed it with six triangles.
    /// </summary>
    /// <param name="shape">The shape to mesh.</param>
    /// <param name="box">Its box (its <c>CheckedBounds</c>).</param>
    /// <param name="fraction">The deflection as a share of the size, more than zero.</param>
    /// <exception cref="ArgumentException">The shape is null, or <paramref name="fraction"/> isn't a finite number more than
    /// zero.</exception>
    public static Result<double> EstimatedDeflection(Shape shape, ShapeBox box, double fraction)
    {
        if (shape.IsDefault)
        {
            throw new KernelArgumentException("The shape is null.", nameof(shape));
        }

        if (!(fraction > 0 && double.IsFinite(fraction)))
        {
            throw new KernelArgumentException("The fraction must be a finite number more than zero.", nameof(fraction));
        }

        var culture = CultureInfo.InvariantCulture;
        if (box.TryGetEnclosure(out BoundingBox enclosure) && Diagonal(enclosure) is > 0 and var size)
        {
            double deflection = size * fraction;
            // A measured box is a size to within its tolerance (decision 2798): the figure is the default's for that size,
            // said as taken from a measured box
            string from = box.Kind == ShapeBoxKind.Measured
                ? string.Create(culture, $"is taken from its box measured from a mesh, to within {box.Tolerance:G6} on each side, as the box asked fell back.")
                : "is taken from a box larger than the shape by an amount not known, so the mesh may be coarser than the default means.";
            return box.IsKnown
                ? deflection
                : Result<double>.Success(deflection, [WithFaces(Diagnostic.Warning(MeshDiagnostics.DeflectionEstimated, string.Create(culture,
                        $"The default deflection, {deflection:G6}, {from} {box.Reason!.Message}"))
                    .WithValue("deflection", deflection), box)]);
        }

        string why = box.Reason?.Message ?? "The shape has no size.";
        // Each edge by its tight box, as Swarf's rule took it: a rational edge's loose box is its control polygon's (306,158
        // across for an edge whose curve spans 2,558). An edge with no finite box (an infinite line beside a part) is left
        // out, and said; only where no edge has one is there nothing to estimate from
        BoundingBox edges = BoundingBox.Empty;
        int unbounded = 0;
        var edgeSet = new Kerf.Engine.Collections.IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(shape, ShapeKind.Edge, edgeSet);
        foreach (Shape edge in edgeSet)
        {
            if (edge.CheckedBounds(optimal: true).TryGetEnclosure(out BoundingBox edgeBox))
            {
                edges = edges.Union(edgeBox);
            }
            else
            {
                unbounded++;
            }
        }

        if (Diagonal(edges) is > 0 and var extent)
        {
            double deflection = extent * fraction;
            string leftOut = unbounded == 0 ? ""
                : string.Create(culture, $" {unbounded} of its {edgeSet.Count} edges {(unbounded == 1 ? "has" : "have")} no finite box either, and {(unbounded == 1 ? "is" : "are")} left out.");
            var warning = Diagnostic.Warning(MeshDiagnostics.DeflectionEstimated, string.Create(culture,
                    $"The default deflection, {deflection:G6}, is taken from the extent of the shape's edges, as no finite box is known to hold it; a face may reach past its edges, and the shape's size isn't known, so the mesh may be finer or coarser than the default would be for its size.{leftOut} {why}"))
                .WithValue("deflection", deflection);
            return Result<double>.Success(deflection, [WithFaces(unbounded == 0 ? warning : warning.WithValue("unbounded-edges", unbounded), box)]);
        }

        string edgesSay = edgeSet.Count == 0 ? "it has no edges" : unbounded == edgeSet.Count ? "no edge of it has a finite box" : "its edges have no extent";
        return Result<double>.Failure(Diagnostic.Error(MeshDiagnostics.DeflectionUnknown,
            $"No default deflection can be had: no finite box is known to hold the shape, and {edgesSay}, so give a deflection. {why}"));
    }

    // The warning with the box's reason's count of faces fallen back (its value faces), so a caller that read it from the
    // box's own warning still can
    private static Diagnostic WithFaces(Diagnostic warning, in ShapeBox box) =>
        box.Reason is { } reason && reason.TryGetValue("faces", out double faces) ? warning.WithValue("faces", faces) : warning;

    // A box's diagonal; 0 for an empty one
    private static double Diagonal(in BoundingBox box)
    {
        if (box.IsEmpty)
        {
            return 0;
        }

        Vector3D size = box.Size;
        return Math.Sqrt(size.X * size.X + size.Y * size.Y + size.Z * size.Z);
    }

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>
        /// The shape's mesh (OCCT's <c>BRepMesh_IncrementalMesh</c>, read out as Kerf.Modeling's and Bento's viewers read
        /// it). The shape isn't changed: it is meshed in a working overlay that is dropped, so its faces hold no
        /// triangles afterwards and it can be meshed from any thread. A face that already holds a mesh fine enough
        /// (one read from a BREP file) keeps it.
        /// </summary>
        /// <returns>The mesh, with a warning (<see cref="MeshDiagnostics.FacesNotMeshed"/>) if some faces couldn't be meshed; or a
        /// failure (<see cref="MeshDiagnostics.Failed"/>, <see cref="MeshDiagnostics.TooLarge"/>, or the engine's error); or a failure
        /// (<see cref="MeshDiagnostics.FacesRefused"/>) carrying the mesh of the other faces; or, if no face could be meshed, a failure
        /// (<see cref="MeshDiagnostics.Failed"/>) carrying the mesh, with its edges' polylines and no triangles. A success or a failure
        /// carrying the mesh also warns (<see cref="MeshDiagnostics.DeflectionExceeded"/>) of faces further from their surfaces than the
        /// deflection, and (<see cref="MeshDiagnostics.VolumeShort"/>) of closed solids whose meshes hold less than the solid by more
        /// than 5% of its volume.</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
        public Result<ShapeMesh> Mesh(MeshOptions? options = null, IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            Shape input = shape.AsShape();
            if (input.IsDefault)
            {
                throw new KernelArgumentException("The shape is null.", nameof(shape));
            }

            // Kerf (decision 2797): watched for approximations kept past their tolerance, as every public boundary is
            return InexactFits.Watched(() => MeshOf(input, options ?? MeshOptions.Default, progress, cancellationToken, checksVolume: true));
        }
    }

    /// <summary>
    /// <see cref="Mesh"/> without its closed solids' meshes compared with the solids by volume
    /// (<see cref="MeshDiagnostics.VolumeShort"/>): for the engine's own callers that mesh coarsely for a purpose of their own
    /// and read no warning of it (the classifier's winding number, the fold check, the writers' range check before they
    /// mesh), which the solid's volume, measured where it isn't kept, would only slow.
    /// </summary>
    internal static Result<ShapeMesh> MeshUnchecked(in Shape shape, MeshOptions options, CancellationToken cancellationToken = default)
    {
        Shape input = shape;
        if (input.IsDefault)
        {
            throw new KernelArgumentException("The shape is null.", nameof(shape));
        }

        return InexactFits.Watched(() => MeshOf(input, options, null, cancellationToken, checksVolume: false));
    }

    private static Result<ShapeMesh> MeshOf(Shape input, MeshOptions options, IProgress<double>? progress, CancellationToken cancellationToken,
                                            bool checksVolume)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var indicator = new ProgressIndicator(cancellationToken, progress);
        ShapeMesh? mesh;
        // The closed solids' meshes by volume (decision 3095), read while the meshes are on the faces, and kept for this
        // operation only (review 1's F5)
        List<MeshVolumes.SolidMesh>? solids = null;
        int status;
        ImmutableArray<ExceededFace> exceeded;
        ImmutableArray<UnmeshedFace> unmeshed;
        ToolParameters parameters = options.ToEngine();
        // A rigid placement of the shape's own is applied last, once, to the as-drawn mesh (decision 2704): so the
        // shape moved or turned meshes as it does where drawn, and a point isn't worked out through two compositions
        Placement own = input.Placement;
        Transform3D? last = own.IsIdentity || Math.Abs(own.Transform.ScaleFactor) != 1.0 ? null : own.Transform;
        Shape drawn = last is null ? input : input.Located(new Placement());
        // The solids' coarse volumes, measured beside the mesher where it meshes in parallel (decision 3096): begun before
        // its working overlay opens, so read from the shapes as they are; a serial mesh measures them after, on this thread
        using MeshVolumes.CoarseMeasure? coarse = checksVolume && options.Parallel ? MeshVolumes.StartCoarse(input, cancellationToken) : null;
        try
        {
            mesh = IncrementalMesh.ReadMeshed(drawn, parameters, target =>
                                              {
                                                  ShapeMesh read = Read(input, drawn, target, options, last);
                                                  solids = checksVolume ? MeshVolumes.Read(target, options.IsRelative ? null : options.Linear) : null;
                                                  return read;
                                              }, indicator.Start(),
                                              out status, out exceeded, out int unproven, out unmeshed, out double kept);
            if (mesh is not null)
            {
                mesh.UnprovenFaces = unproven;
                mesh.KeptDeflection = kept;
            }
        }
        catch (OperationCanceledException canceled)
        {
            Cancellation.Rethrow(canceled);
            throw;
        }
        catch (MeshTooLargeException e)
        {
            return Result<ShapeMesh>.Failure(Diagnostic.Error(MeshDiagnostics.TooLarge, e.Message));
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || ExpectedFailures.Is(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<ShapeMesh>.Failure(OperationDiagnostics.FromException(e));
        }

        Cancellation.ThrowIfRequested(cancellationToken);
        if (mesh is null)
        {
            return Result<ShapeMesh>.Failure(Diagnostic.Error(MeshDiagnostics.Failed, "The shape couldn't be meshed."));
        }

        if (last is not null)
        {
            // The faces the caller knows: the input's, placed
            exceeded = [.. exceeded.Select(f => f with { Face = f.Face.MovedAsPlacement(own) })];
            unmeshed = [.. unmeshed.Select(f => f with { Face = f.Face.MovedAsPlacement(own) })];
        }

        ImmutableArray<Diagnostic> warnings = exceeded.IsEmpty ? [] : [DeflectionWarning(exceeded, options.IsRelative, null)];
        if (mesh.UnsharedEdges.Count > 0)
        {
            warnings = warnings.Add(UnsharedWarning(mesh.UnsharedEdges, null));
        }

        // Kerf (decision 3095): a closed solid's mesh holding noticeably less than the solid says so, as the deflection
        // bounds a distance, not a volume
        if (solids is { Count: > 0 })
        {
            warnings = warnings.AddRange(MeshVolumes.Warnings(input, solids, options.Linear, options.IsRelative, null, cancellationToken, coarse));
        }
        if (parameters.Budget is { RefusedFaces: > 0 and int refused })
        {
            return Result<ShapeMesh>.Invalid(mesh, Diagnostic.Error(MeshDiagnostics.FacesRefused,
                $"{refused} {(refused == 1 ? "face was" : "faces were")} refused and left without triangles: their mesh would "
                + "take far more memory than their size and the deflection justify, as a damaged surface or range in a file does."), warnings);
        }

        if ((status & (int)Engine.Meshing.Model.StatusModel.Failure) != 0)
        {
            // A face left without a triangle of any area counts as not meshed, whether or not a step of the mesher said so
            // (decision 2742): a revolved offset of a cusp meshed to no triangles in silence. The shape fails where no face
            // holds a triangle of any area; faces a step failed that keep triangles with area are said, as before
            if (mesh.TriangleCount == 0 || unmeshed.Count(f => f.Empty) >= mesh.Faces.Count)
            {
                // Not one face meshed: an invalid result, never a success (decision 1742), carrying the edges' polylines
                var failed = Diagnostic.Error(MeshDiagnostics.Failed, mesh.TriangleCount == 0
                    ? "No face could be meshed: the mesh has no triangles."
                    : "No face could be meshed: the mesh has no triangle of any area.");
                return Result<ShapeMesh>.Invalid(mesh, unmeshed.IsEmpty ? failed : failed.WithShapes(unmeshed.Select(f => f.Face)), warnings);
            }

            return Result<ShapeMesh>.Success(mesh, [NotMeshedWarning(unmeshed, null), .. warnings]);
        }

        return Result<ShapeMesh>.Success(mesh, warnings);
    }

    /// <summary>
    /// The warning (<see cref="MeshDiagnostics.DeflectionExceeded"/>) for faces whose meshes are, or may be, further from the surface than
    /// the deflection, naming them, of the part named <paramref name="part"/> if given (decisions 2071, 2868, 2869).
    /// </summary>
    internal static Diagnostic DeflectionWarning(ImmutableArray<ExceededFace> faces, bool relative, string? part)
    {
        // The furthest: by a point proven past its deflection where one is, otherwise by the bound. A point measured only
        // from its foot isn't proven, as a nearer part of the surface may lie elsewhere
        static bool Past(ExceededFace f) => f.Measured > f.Limit && f.Kind != FootKind.Local;
        bool anyPast = faces.Any(Past);
        ExceededFace worst = faces[0];
        foreach (ExceededFace face in faces)
        {
            if (anyPast ? Past(face) && (!Past(worst) || face.Measured / face.Limit > worst.Measured / worst.Limit)
                        : face.Deviation / face.Limit > worst.Deviation / worst.Limit)
            {
                worst = face;
            }
        }

        const int listed = 10;
        string indices = string.Join(", ", faces.Take(listed).Select(f => f.Index.ToString(CultureInfo.InvariantCulture)))
                         + (faces.Length > listed ? $" and {faces.Length - listed} more" : "");
        string of = part is null ? "" : $" of {part}";
        string deflection = string.Create(CultureInfo.InvariantCulture, $"{worst.Limit:G4}{(relative ? " (relative mode's for that face)" : "")}");
        // Past the deflection at a point measured, or only by the bound: a mesh the bound can't confirm within it says so in
        // those words, as it may be within (decision 2868). A point's distance is said as it is: in closed form; at least,
        // where its nearest was searched for from the poles; or from its foot, nearest only about it. A point whose foot
        // wasn't found is said as at most, and a bound sampled, not proven, says so (decision 2869)
        bool past = Past(worst);
        string bound = string.Create(CultureInfo.InvariantCulture, $"{worst.Deviation:G4}")
                       + (worst.Proven ? "" : ", a bound from the surface's curvature sampled, not proven, on this kind of surface");
        string unfooted = worst.Unfooted > worst.Limit && worst.Unfooted > worst.Measured
            ? string.Create(CultureInfo.InvariantCulture, $", and a point that couldn't be footed on the surface is at most {worst.Unfooted:G4} from it")
            : "";
        string distance = worst.Kind switch
        {
            FootKind.Exact => string.Create(CultureInfo.InvariantCulture, $"is {worst.Measured:G4} from it"),
            FootKind.AtLeast => string.Create(CultureInfo.InvariantCulture, $"is at least {worst.Measured:G4} from it"),
            _ => string.Create(CultureInfo.InvariantCulture, $"is {worst.Measured:G4} from its foot on it, the nearest point about it, though not proven the nearest of all"),
        };
        string figures = past
            ? string.Create(CultureInfo.InvariantCulture,
                $"a point of it {distance}, {worst.Measured / worst.Limit:F3} times the deflection of {deflection}{unfooted}, and the mesh up to {bound}")
            : worst.Measured > 0
                ? string.Create(CultureInfo.InvariantCulture,
                    $"it couldn't be confirmed within the deflection of {deflection}: its furthest point measured {distance}, {worst.Measured / worst.Limit:F3} times the deflection{unfooted}, but the bound on the mesh is {bound}")
                : $"it couldn't be confirmed within the deflection of {deflection}: no point of it was measured{unfooted}, but the bound on the mesh is {bound}";
        // Why it stays off: a face is made only to twice its edges' largest tolerance, and an edge's points are both its
        // faces', so where the edge is off the surface the mesh is too (decision 84401)
        string raised = worst.Raised > worst.Limit
            ? string.Create(CultureInfo.InvariantCulture, $"Its edges' tolerances raise the deflection it is made to, to {worst.Raised:G4}. The largest is {ShapeTool.MaxFaceTolerance(ShapeCasts.Face(worst.Face)):G4}.")
            : "";
        string why = worst.Edges > worst.Limit
            ? string.Create(CultureInfo.InvariantCulture, $"{raised}{(raised.Length > 0 ? " " : "")}Its edges are up to {worst.Edges:G4} from its surface, and the mesh follows them.")
            : raised.Length > 0 ? raised
            // (a mesh only its bound can't confirm is left alone on purpose, decision 84402)
            : worst.Measured <= worst.Limit && worst.Unfooted <= worst.Limit ? "No point of it was measured past that, and the mesher doesn't refine a mesh for its bound alone."
            : $"The mesher couldn't refine {(faces.Length == 1 ? "it" : "them")} further.";
        // A mesh further off than its edges account for says so, or their figure would read as the mesh's own
        double accounted = Math.Max(worst.Raised, worst.Limit) + (worst.Edges > worst.Limit ? worst.Edges : 0.0);
        if ((raised.Length > 0 || worst.Edges > worst.Limit) && Math.Max(worst.Measured, worst.Deviation) > accounted)
        {
            why += past && worst.Measured > accounted
                ? " That doesn't account for all of it: the mesher couldn't refine it further."
                : " It couldn't be confirmed within that either.";
        }

        string message = faces.Length == 1
            ? $"Face {worst.Index}{of} {(past ? "is" : "may be")} further from its surface than the deflection: {figures}. {why}"
            : $"{faces.Length} faces{of} (faces {indices}) {(faces.All(Past) ? "are" : anyPast ? "are, or may be," : "may be")} further from their surfaces than the deflection: the furthest, face {worst.Index}: "
              + $"{figures}. {why}";
        return Diagnostic.Warning(MeshDiagnostics.DeflectionExceeded, message).WithShapes(faces.Select(f => f.Face))
            .WithValue("largest", worst.Deviation).WithValue("measured", worst.Measured).WithValue("tolerance", worst.Limit)
            // Whether the mesh is off or only may be, as the words say, for a caller that can't read them: 1 where a point
            // is proven past its deflection, 0 where only the bound couldn't confirm the mesh within it
            .WithValue("proven", past ? 1 : 0)
            // How far the furthest face's own edges are from its surface: over the tolerance, the part's edges are loose, and
            // no finer mesh is nearer there
            .WithValue("edges", worst.Edges);
    }

    /// <summary>
    /// The warning (<see cref="MeshDiagnostics.FacesNotMeshed"/>) for faces not meshed, naming them (their places among the shape's faces,
    /// and <c>Shapes</c>), of the part named <paramref name="part"/> if given, which a file then lacks (decision 2742); saying
    /// they have no triangle of any area only where none has.
    /// </summary>
    internal static Diagnostic NotMeshedWarning(ImmutableArray<UnmeshedFace> faces, string? part)
    {
        string of = part is null ? "" : $" of {part}";
        string lacks = part is null ? "" : faces.Length == 1 ? ", so the file lacks it" : ", so the file lacks them";
        if (faces.IsEmpty)
        {
            // Failed by a step of the mesher that names no face
            return Diagnostic.Warning(MeshDiagnostics.FacesNotMeshed, $"Some faces{of} couldn't be meshed: they have no triangles{lacks}.");
        }

        const int listed = 10;
        string indices = string.Join(", ", faces.Take(listed).Select(f => f.Index.ToString(CultureInfo.InvariantCulture)))
                         + (faces.Length > listed ? $" and {faces.Length - listed} more" : "");
        // Why, only where it is so of every face: a face a step of the mesher failed may keep triangles with area
        bool empty = faces.All(f => f.Empty);
        string message = faces.Length == 1
            ? $"Face {indices}{of} couldn't be meshed{(empty ? ": it has no triangle of any area" : "")}{lacks}."
            : string.Create(CultureInfo.InvariantCulture,
                $"{faces.Length} faces{of} (faces {indices}) couldn't be meshed{(empty ? ": they have no triangle of any area" : "")}{lacks}.");
        return Diagnostic.Warning(MeshDiagnostics.FacesNotMeshed, message).WithShapes(faces.Select(f => f.Face));
    }

    /// <summary>
    /// The warning (<see cref="MeshDiagnostics.PointsUnshared"/>) for edges whose points couldn't be shared, naming them, of the part named
    /// <paramref name="part"/> if given.
    /// </summary>
    internal static Diagnostic UnsharedWarning(IReadOnlyList<Shape> edges, string? part)
    {
        string of = part is null ? "" : $" of {part}";
        string count = edges.Count == 1 ? "An edge" : string.Create(CultureInfo.InvariantCulture, $"{edges.Count} edges");
        return Diagnostic.Warning(MeshDiagnostics.PointsUnshared, $"{count}{of} couldn't share {(edges.Count == 1 ? "its" : "their")} points between the faces meeting there "
            + "(no polygon on one face, or polygons of different lengths), so the mesh may be open along "
            + (edges.Count == 1 ? "it." : "them.")).WithShapes(edges);
    }

    // Reads the meshes while the mesher's overlay is open: target is what was meshed (the input, or it unplaced), or a copy
    // of it of the same structure; each point is placed by last
    private static ShapeMesh Read(in Shape input, in Shape meshed, in Shape target, MeshOptions options, Transform3D? last)
    {
        List<Shape> faces = MeshExtraction.Faces(target), edges = MeshExtraction.Edges(target);
        MeshBuffers buffers = MeshExtraction.Extract(target, faces, edges, options.EdgeDeflection ?? options.Linear,
                                                     options.Angular, out Triangulation?[] triangulations, out Placement[] placements, last);
        // The edges whose points couldn't be shared, as the caller knows them: by their place among the edges
        IReadOnlyList<Shape> unshared = buffers.UnsharedEdges;
        List<Shape> targetEdges = edges;
        if (!ReferenceEquals(meshed.TShape(), target.TShape()) || last is not null)
        {
            // The sub-shapes the caller knows: the input's, in the same order as the copy's
            faces = MeshExtraction.Faces(input);
            edges = MeshExtraction.Edges(input);
        }

        if (unshared.Count > 0)
        {
            var index = new Dictionary<Shape, int>(ShapeHasher.Instance);
            for (int i = 0; i < targetEdges.Count; i++)
            {
                index.TryAdd(targetEdges[i], i);
            }

            // An edge met through a face carries the face's placement, which the list's does too; one not in the list is
            // the target's own, named as found
            unshared = [.. unshared.Select(e => index.TryGetValue(e, out int i) ? edges[i] : e)];
        }

        return new ShapeMesh(input, options, buffers, faces, edges, triangulations, placements) { UnsharedEdges = unshared };
    }
}
