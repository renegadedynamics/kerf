// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Meshing;

/// <summary>The codes of what keeps a mesh from bounding a solid, and of what was turned round to make it (decision 2804).</summary>
public static class MeshDiagnostics
{
    /// <summary>An error: an edge with one triangle, a hole in the surface: <c>mesh.open</c>, with <c>count</c> and the first <c>triangle</c> (from 1). A warning where a closed solid's mesh, just made, is open (decision 84406), with <c>count</c> and the solid's place, <c>solid</c>.</summary>
    public static DiagnosticCode Open { get; } = new("mesh.open");

    /// <summary>An error: an edge of more than two triangles, or a point whose triangles make more than one fan:
    /// <c>mesh.non-manifold</c>, with <c>count</c> and the first <c>triangle</c> or <c>point</c>.</summary>
    public static DiagnosticCode NonManifold { get; } = new("mesh.non-manifold");

    /// <summary>An error: the triangles can't all be wound one way (a surface with one side): <c>mesh.non-orientable</c>.</summary>
    public static DiagnosticCode NonOrientable { get; } = new("mesh.non-orientable");

    /// <summary>A warning: triangles wound against their neighbours, turned round: <c>mesh.flipped</c>, with <c>count</c>
    /// and the first <c>triangle</c>.</summary>
    public static DiagnosticCode Flipped { get; } = new("mesh.flipped");

    /// <summary>A warning: a closed piece whose every triangle faced in, turned round: <c>mesh.inside-out</c>, with
    /// <c>count</c> (pieces) and a <c>triangle</c> of the first.</summary>
    public static DiagnosticCode InsideOut { get; } = new("mesh.inside-out");

    /// <summary>An error: a triangle of no area (corners at one place or in a line, exactly), or one that would be a
    /// face narrower than the tolerance: <c>mesh.degenerate</c>, with <c>count</c> and the first <c>triangle</c>.</summary>
    public static DiagnosticCode Degenerate { get; } = new("mesh.degenerate");

    /// <summary>An error: triangles that cross or touch where they share no edge: <c>mesh.self-intersecting</c>, with
    /// <c>count</c> (up to 1,000) and the first pair, <c>triangle</c> and <c>other</c>.</summary>
    public static DiagnosticCode SelfIntersecting { get; } = new("mesh.self-intersecting");

    /// <summary>An error: a shell lies inside another of the same object facing the same way, a region inside twice, or a
    /// shell whose facing can't be read (half its triangles each way) meets another (decision 2811): <c>mesh.nested</c>,
    /// with a <c>triangle</c> of each. A cavity's triangles face into it.</summary>
    public static DiagnosticCode Nested { get; } = new("mesh.nested");

    /// <summary>A warning: a cavity lies inside several outward solids of other objects at once, which overlap there, and is
    /// made the cavity of the smallest alone, the others staying solid round it (decision 2811): <c>mesh.cavity-ambiguous</c>,
    /// with a <c>triangle</c> of the cavity, one of the solid it was given to as <c>other</c>, and how many hold it as
    /// <c>count</c>.</summary>
    public static DiagnosticCode CavityAmbiguous { get; } = new("mesh.cavity-ambiguous");

    /// <summary>A warning: flat triangles were merged into faces whose corners are off their planes by more than Kerf's
    /// 1e-7, so the solid's tolerances there are raised to hold them: <c>mesh.faces-merged</c>, with the planar
    /// <c>tolerance</c> used, the <c>largest</c> tolerance given and how many <c>faces</c> carry more than 1e-7.</summary>
    public static DiagnosticCode FacesMerged { get; } = new("mesh.faces-merged");

    /// <summary>An error: the solid would take more memory than <see cref="MeshSolidOptions.MaxMemoryBytes"/>:
    /// <c>mesh.limit-exceeded</c>, with <c>faces</c>, the <c>estimate</c> and the <c>limit</c> in bytes.</summary>
    public static DiagnosticCode LimitExceeded { get; } = new("mesh.limit-exceeded");

    /// <summary>
    /// A default deflection estimated where the shape's size isn't known: <c>mesh.deflection-estimated</c> (decision
    /// 2680), a warning giving the deflection (its value <c>deflection</c>), what it was taken from (its box measured from a
    /// mesh, to within its tolerance, decision 2798; a box larger than the shape, so the mesh may be coarser than the
    /// defaults mean; or the extent of its edges, so it may be finer or coarser, as
    /// the shape's size isn't known; its value <c>unbounded-edges</c> counting any edges left out as they have no finite box)
    /// and why the box isn't known (the box's reason, whose value <c>faces</c> it carries). Kerf's defaults
    /// (<c>Renderer.DefaultMeshOptions</c>, Kerf.Modeling's <c>MeshOptions.For</c> and so <c>Triangulate()</c>) give it.
    /// </summary>
    public static DiagnosticCode DeflectionEstimated { get; } = new("mesh.deflection-estimated");

    /// <summary>
    /// Some faces' meshes are further from their surfaces than the deflection: <c>mesh.deflection-exceeded</c>, a
    /// warning naming the faces (<c>Shapes</c>) and giving the furthest, as a share of the deflection and in model units
    /// (decision 2071), and carrying them as its values <c>largest</c> (the most the mesh can be from the surface, never
    /// understated where the bound's assumption holds), <c>measured</c> (the furthest point of it measured),
    /// <c>tolerance</c> (the deflection that face was kept to) and <c>proven</c> (1 where a point is proven further than the
    /// deflection, so the mesh is off; 0 where only the bound couldn't confirm it within, so it may be). Every face's mesh is bounded once made: a plane's, a cylinder's and a sphere's triangles exactly, a cone's
    /// by a bound in closed form, any other surface's by its points' distances on a grid over each triangle plus the
    /// interpolation's error from the surface's second derivatives (decision 2868). Each sphere and torus is also measured as
    /// it's meshed and refined until it keeps to the deflection; a face that still misses it stays as it is, and the mesh
    /// says so. A B-spline extrusion meshed at 0.001 was 0.0107 from its surface.
    /// </summary>
    public static DiagnosticCode DeflectionExceeded { get; } = new("mesh.deflection-exceeded");

    /// <summary>
    /// A closed solid's mesh holds less than the solid by more than 5% of its volume: <c>mesh.volume-short</c> (decision
    /// 3095), a warning naming the solid (<c>Shapes</c>) and giving the shortfall as a share of the solid's volume, the
    /// deflection, and a finer one to try, with its values <c>shortfall</c> (a share: 0.0786 for 7.86%), <c>volume</c> (the
    /// solid's: the kept figure, or the coarse one where that decided, within about 1e-2 of it by its tolerance), <c>mesh-volume</c>, <c>deflection</c> (relative where the mesh's is), <c>bound</c> (the mesh's area times
    /// each face's deflection, as a share of the solid's volume: about the most a mesh within its deflection can lose) and
    /// <c>solid</c> (its place among the shape's solids, from 0). The mesher bounds a distance, not a volume: a deflection
    /// coarse against a part's thin features keeps every point within it and still loses much of the volume (a ruled loft of
    /// ellipses 5 × 0.5 meshed 7.86% short, every point within 0.90 of the deflection). A shortfall past <c>bound</c> means
    /// the mesh is off its surface; within it, that the deflection is coarse for the part. Only forward and reversed faces
    /// count, as in the solid's volume. Open shells, solids with a face not meshed, and solids whose volume can't be
    /// measured aren't compared; a mesh holding more than its solid is <see cref="VolumeMismatch"/>'s to say.
    /// </summary>
    public static DiagnosticCode VolumeShort { get; } = new("mesh.volume-short");

    /// <summary>
    /// A closed solid's mesh holds more or less than the solid by more than a mesh within its deflection could:
    /// <c>mesh.volume-mismatch</c> (decision 88206), a warning naming the solid (<c>Shapes</c>), where it is off by more than half as much
    /// again as its area times the deflection. Either the mesh is off the solid's faces somewhere, or the solid itself is wrong (a
    /// face folded over, or faces that pass through each other), as its volume isn't what its faces enclose. Its values:
    /// <c>volume</c> (the solid's), <c>mesh-volume</c>, <c>deflection</c> (relative where the mesh's is), <c>bound</c> (that area times the
    /// deflection, as a share of the solid's volume) and <c>solid</c> (its place among the shape's solids, from 0). Not said beside
    /// <see cref="VolumeShort"/> or <see cref="Open"/> of the same solid, which say more.
    /// </summary>
    public static DiagnosticCode VolumeMismatch { get; } = new("mesh.volume-mismatch");

    /// <summary>
    /// No default deflection can be had: <c>mesh.deflection-unknown</c> (decision 2680), an error where no finite box is
    /// known to hold the shape and no edge of it has a finite box with an extent either, saying why: a deflection must be
    /// given.
    /// </summary>
    public static DiagnosticCode DeflectionUnknown { get; } = new("mesh.deflection-unknown");

    /// <summary>The code of a warning that some faces couldn't be meshed: <c>mesh.faces-not-meshed</c>.</summary>
    public static DiagnosticCode FacesNotMeshed { get; } = new("mesh.faces-not-meshed");

    /// <summary>
    /// Some faces were refused, as what their mesh would take is out of proportion to the face, from a damaged surface or
    /// range (decision 1942): <c>mesh.faces-refused</c>. The failure carries the rest of the mesh.
    /// </summary>
    public static DiagnosticCode FacesRefused { get; } = new("mesh.faces-refused");

    /// <summary>The code of a mesh that couldn't be made: <c>mesh.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("mesh.failed");

    /// <summary>The code of <see cref="MeshParts.Problem"/>: <c>mesh.mixed-with-faces</c>.</summary>
    public static DiagnosticCode MixedWithFaces { get; } = new("mesh.mixed-with-faces");

    /// <summary>
    /// A warning that some edges' points couldn't be shared between the faces meeting them, so the mesh may be open along
    /// them: <c>mesh.points-unshared</c> (decision 2704), naming the edges (<c>Shapes</c>). An edge without a polygon on
    /// one of its faces, or with polygons of different numbers of nodes; not met in a mesh the mesher made whole.
    /// </summary>
    public static DiagnosticCode PointsUnshared { get; } = new("mesh.points-unshared");

    /// <summary>The mesh would pass <see cref="MeshOptions.MaxTriangles"/>.</summary>
    public static DiagnosticCode TooLarge { get; } = new("mesh.too-large");
}

/// <summary>How <see cref="TriangleMesh.ToSolid"/> makes a solid of a mesh.</summary>
public sealed record MeshSolidOptions
{
    /// <summary>The options by default: the mesh's own planar tolerance, and a gibibyte at most.</summary>
    public static MeshSolidOptions Default { get; } = new();

    /// <summary>
    /// How far a corner may be from the plane of the face its triangle is merged into, in the mesh's units: null for the
    /// mesh's own (<see cref="TriangleMesh.PlanarTolerance"/>), 0 to merge nothing (a face for each triangle). The
    /// solid's vertices and edges carry the distance they are off their faces' planes as their tolerances, so it is
    /// valid by Kerf's own check, and its volume is the mesh's to within the merged faces' area times the tolerance.
    /// </summary>
    public double? PlanarTolerance { get; init; }

    /// <summary>
    /// The most memory the solid may take, in bytes, by an estimate of about 2.1 KB for each face of one triangle
    /// (measured: 214 MB for 99,904; a merged face costs more for its longer boundary): a gibibyte by default, about
    /// 500,000 such faces, so a model of that size leaves a 16 GB machine room for its Booleans.
    /// </summary>
    public long MaxMemoryBytes { get; init; } = 1L << 30;

    /// <summary>
    /// The tolerance past which a merged face is warned of (<c>mesh.faces-merged</c>), in the mesh's units: 0.001 by
    /// default, a thousandth of a millimetre. Below it the
    /// merge is said by <see cref="MeshSolid"/>'s figures alone, which <see cref="TriangleMesh.MakeSolid"/> gives.
    /// </summary>
    public double MergeWarningThreshold { get; init; } = 0.001;
}

/// <summary>
/// A mesh's solid and what merging its flat triangles did (decision 2809): the planar tolerance used, the largest
/// tolerance a merged face was given, and how many merged faces carry more than Kerf's 1e-7. Always given here, whether
/// or not the warning <c>mesh.faces-merged</c> was (it is, past <see cref="MeshSolidOptions.MergeWarningThreshold"/>).
/// </summary>
public sealed record MeshSolid
{
    /// <summary>The solid, or a compound of solids.</summary>
    public required Shape Solid { get; init; }

    /// <summary>The planar tolerance the faces were merged to.</summary>
    public required double PlanarTolerance { get; init; }

    /// <summary>The largest tolerance a merged face was given (1e-7 where none needed more).</summary>
    public required double LargestTolerance { get; init; }

    /// <summary>How many merged faces carry a tolerance past 1e-7.</summary>
    public required int FacesWithRaisedTolerance { get; init; }
}

public sealed partial class TriangleMesh
{
    // The bytes a solid's face, edge and vertex take, roughly (decision 2806): a face of one triangle with its share of
    // three edges and of three vertices came to 2,145 bytes held in a sphere of 99,904 faces
    private const long FaceBytes = 900, EdgeBytes = 700, VertexBytes = 200;

    private MeshAnalysis? _analysis;

    /// <summary>The mesh as a closed surface, worked out once (the mesh never changes, so it may be shared).</summary>
    internal MeshAnalysis Analysis(CancellationToken cancellationToken = default)
    {
        if (Volatile.Read(ref _analysis) is { } known)
        {
            return known;
        }

        var made = MeshAnalysis.Of(_positions, _corners, UnitStarts, cancellationToken);
        return Interlocked.CompareExchange(ref _analysis, made, null) ?? made;
    }

    /// <summary>
    /// The distance by which a corner may be off the plane of a face its triangle is merged into, by default (decision
    /// 2803): 2^-22 of the mesh's size (the longest side of its box), at least Kerf's 1e-7, so a part merges alike
    /// wherever it sits. A mesh read from STL, whose corners the format holds in single precision, merges at no less than
    /// four units of single precision at its largest coordinate, 2^-22 of it: the corners of one flat face of such a
    /// file are off its plane by up to about a unit there, which no finer distance can see past.
    /// </summary>
    public double PlanarTolerance
    {
        get
        {
            MeshAnalysis analysis = Analysis();
            return analysis.IsSound ? PlanarTolerances(analysis).Max() : Shelled(Bounds, PrecisionFloor);
        }
    }

    // A shell's planar tolerance by default: 2^-22 of its size, at least 1e-7, and at least its file's floor
    private static double Shelled(BoundingBox box, double floor)
    {
        double size = Math.Max(box.Maximum.X - box.Minimum.X, Math.Max(box.Maximum.Y - box.Minimum.Y, box.Maximum.Z - box.Minimum.Z));
        return Math.Max(Math.Max(Tolerances.Linear, Math.ScaleB(size, -22)), floor);
    }

    /// <summary>
    /// Each triangle's planar tolerance by default, its shell's (decision 2811): 2^-22 of the shell's size, at least 1e-7,
    /// and at least the precision floor of the file its unit came from, so each shell merges by its own size and file
    /// wherever it sits and whatever else is in the shape.
    /// </summary>
    internal double[] PlanarTolerances(MeshAnalysis analysis)
    {
        double[] p = analysis.Points;
        int[] tri = analysis.Triangles, piece = analysis.Piece;
        int shells = piece.Length == 0 ? 0 : piece.Max() + 1;
        var lo = new double[3 * shells];
        var hi = new double[3 * shells];
        var floor = new double[shells];
        Array.Fill(lo, double.PositiveInfinity);
        Array.Fill(hi, double.NegativeInfinity);
        int unit = 0;
        for (int t = 0; t < piece.Length; t++)
        {
            while (unit + 1 < UnitStarts.Length && t >= UnitStarts[unit + 1])
            {
                unit++;
            }

            int k = piece[t];
            floor[k] = Math.Max(floor[k], UnitFloors.Length == 0 ? PrecisionFloor : UnitFloors[unit]);
            for (int c = 0; c < 3; c++)
            {
                for (int axis = 0; axis < 3; axis++)
                {
                    double x = p[3 * tri[3 * t + c] + axis];
                    lo[3 * k + axis] = Math.Min(lo[3 * k + axis], x);
                    hi[3 * k + axis] = Math.Max(hi[3 * k + axis], x);
                }
            }
        }

        var byShell = new double[shells];
        for (int k = 0; k < shells; k++)
        {
            byShell[k] = Shelled(new BoundingBox(new Point3D(lo[3 * k], lo[3 * k + 1], lo[3 * k + 2]), new Point3D(hi[3 * k], hi[3 * k + 1], hi[3 * k + 2])), floor[k]);
        }

        var tolerances = new double[piece.Length];
        for (int t = 0; t < piece.Length; t++)
        {
            tolerances[t] = byShell[piece[t]];
        }

        return tolerances;
    }

    /// <summary>
    /// The least planar tolerance the points' own precision allows: for a mesh read from STL, 2^-22 of the largest
    /// coordinate the file held (four single-precision units there), fixed when it is read and kept wherever the mesh is
    /// placed after, as the rounding is the file's; 0 for a mesh made from doubles.
    /// </summary>
    internal double PrecisionFloor { get; init; }

    /// <summary>The triangles where each unit starts (a face of its own, or the faces open alone gathered): points are
    /// one only within a unit (decision 2811).</summary>
    internal int[] UnitStarts { get; init; } = [0];

    /// <summary>Each unit's precision floor, its file's; empty for one unit, whose floor is <see cref="PrecisionFloor"/>.</summary>
    internal double[] UnitFloors { get; init; } = [];

    /// <summary>
    /// The solid these triangles bound (decisions 2803 to 2806): its faces flat, each the triangles
    /// in one plane to within <see cref="MeshSolidOptions.PlanarTolerance"/> merged, its edges straight, shared by the
    /// faces on either side as the triangles share them, so nothing is sewn. Points are one where their numbers are
    /// equal, and only then. Several pieces are several solids (a compound), a piece inside another facing in its cavity.
    /// </summary>
    /// <returns>
    /// The solid (or a compound of solids), checked valid by Kerf's own check, with the warnings <c>mesh.flipped</c> and
    /// <c>mesh.inside-out</c> where triangles were turned round to face out; or a failure: <c>mesh.open</c>,
    /// <c>mesh.non-manifold</c>, <c>mesh.non-orientable</c>, <c>mesh.degenerate</c>, <c>mesh.self-intersecting</c> (every
    /// pair of triangles is checked, exactly, every time) or <c>mesh.limit-exceeded</c>; <c>kerf.invalid-result</c> would be a
    /// fault of this code, as every mesh that passes the checks should build.
    /// </returns>
    public Result<Shape> ToSolid(MeshSolidOptions? options = null, CancellationToken cancellationToken = default) =>
        MakeSolid(options, cancellationToken).Select(made => made.Solid);

    /// <summary>
    /// <see cref="ToSolid"/> with what merging did (decision 2809): the planar tolerance, the largest tolerance a merged
    /// face was given and how many carry more than 1e-7, given whether or not they pass the warning's threshold.
    /// </summary>
    public Result<MeshSolid> MakeSolid(MeshSolidOptions? options = null, CancellationToken cancellationToken = default)
    {
        options ??= MeshSolidOptions.Default;
        // The solid by default is kept, as the mesh never changes: a mesh cut again isn't made a solid again
        if (options == MeshSolidOptions.Default)
        {
            if (Volatile.Read(ref _solid) is { } kept)
            {
                return kept.Value;
            }

            var made = new System.Runtime.CompilerServices.StrongBox<Result<MeshSolid>>(Watched(options, cancellationToken));
            return (Interlocked.CompareExchange(ref _solid, made, null) ?? made).Value;
        }

        return Watched(options, cancellationToken);
    }

    // Kerf (decision 3010): the solid made inside the scope every public boundary opens, so that a fit kept past its
    // tolerance is its warning and a measure its check couldn't confirm its failure, never a throw
    private Result<MeshSolid> Watched(MeshSolidOptions options, CancellationToken cancellationToken) =>
        InexactFits.Watched(() => Solid(options, cancellationToken));

    // A result is a value, so it is kept in a box that can be swapped in once
    private System.Runtime.CompilerServices.StrongBox<Result<MeshSolid>>? _solid;

    private Result<MeshSolid> Solid(MeshSolidOptions options, CancellationToken cancellationToken)
    {
        if (options.PlanarTolerance is { } asked && (!(asked >= 0) || double.IsInfinity(asked)))
        {
            throw new KernelArgumentOutOfRangeException(nameof(options), asked, "The planar tolerance is a distance of 0 or more.");
        }

        MeshAnalysis analysis = Analysis(cancellationToken);
        if (!analysis.IsSound)
        {
            return Result<MeshSolid>.Failure([.. analysis.Errors]);
        }

        // Each shell merges at its own tolerance by default: its size's and its file's floor (decisions 2803 and 2811)
        double[] tolerances = options.PlanarTolerance is { } given ? [.. Enumerable.Repeat(given, TriangleCount)] : PlanarTolerances(analysis);
        double tolerance = tolerances.Length == 0 ? Tolerances.Linear : tolerances.Max();
        var faces = MeshFaces.Merge(analysis, tolerances);
        if (faces.Narrow is { } narrow)
        {
            return Result<MeshSolid>.Failure(Diagnostic.Error(MeshDiagnostics.Degenerate, string.Create(CultureInfo.InvariantCulture,
                    $"Triangle {narrow + 1} is narrower than Kerf's tolerance (1e-7) and lies in no plane with its neighbours, so it can't be a face of its own.")).WithValue("count", 1).WithValue("triangle", narrow + 1));
        }

        long estimate = FaceBytes * faces.Count + EdgeBytes * faces.EdgeCount + VertexBytes * faces.VertexCount;
        if (estimate > options.MaxMemoryBytes)
        {
            return Result<MeshSolid>.Failure(Diagnostic.Error(MeshDiagnostics.LimitExceeded, string.Create(CultureInfo.InvariantCulture,
                    $"The solid would have {faces.Count} faces and take about {estimate / 1e6:F0} MB, past the limit of {options.MaxMemoryBytes / 1e6:F0} MB (MeshSolidOptions.MaxMemoryBytes): its flat faces are merged already, so the mesh has too many triangles off any plane to model with. Simplify it, or raise the limit where the memory is there."))
                .WithValue("faces", faces.Count).WithValue("estimate", estimate).WithValue(DiagnosticValue.Limit, options.MaxMemoryBytes));
        }

        Cancellation.ThrowIfRequested(cancellationToken);
        Shape solid;
        try
        {
            solid = faces.Build(analysis);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return Result<MeshSolid>.Failure(Diagnostic.Error(DiagnosticCode.InvalidResult, $"The solid of the mesh couldn't be built: {e.Message}"));
        }
        catch (MeshFaces.TooShortException e)
        {
            return Result<MeshSolid>.Failure(Diagnostic.Error(MeshDiagnostics.Degenerate, string.Create(CultureInfo.InvariantCulture,
                    $"An edge from point {e.From} to point {e.To} is shorter than Kerf's tolerance (1e-7), so it can't be an edge of the solid.")).WithValue("count", 1));
        }

        if (Checked(solid, analysis, faces.Slack) is { } wrong)
        {
            return Result<MeshSolid>.Failure(wrong);
        }

        // Where a merged face's corners are off its plane by more than Kerf's own tolerance, the solid's tolerances there
        // say so, and so does this (the owner, 3 December 2026: t is stated)
        var warnings = new List<Diagnostic>(analysis.Warnings);
        if (faces.Largest > options.MergeWarningThreshold)
        {
            warnings.Add(Diagnostic.Warning(MeshDiagnostics.FacesMerged, string.Create(CultureInfo.InvariantCulture,
                    $"Flat triangles were merged into faces to within {tolerance:G3} of their planes: {faces.Raised} {(faces.Raised == 1 ? "face's" : "faces'")} corners are off its plane by up to {faces.Largest:G3}, which the solid's tolerances there hold."))
                .WithValue("tolerance", tolerance).WithValue("largest", faces.Largest).WithValue("faces", faces.Raised));
        }

        var result = new MeshSolid { Solid = solid, PlanarTolerance = tolerance, LargestTolerance = Math.Max(Tolerances.Linear, faces.Largest), FacesWithRaisedTolerance = faces.Raised };
        return Result<MeshSolid>.Success(result, [.. warnings]);
    }

    /// <summary>
    /// The error if the solid isn't the mesh's, or null (decision 2803): never valid by luck, it is checked as every
    /// operation's result is, and its volume against the triangles', within <paramref name="slack"/> (its merged faces'
    /// areas times their tolerances) and 1e-9 of it. Every mesh that passes the mesh's checks should pass these; they are
    /// what stands between a fault here and a wrong solid.
    /// </summary>
    internal static Diagnostic? Checked(Shape solid, MeshAnalysis analysis, double slack)
    {
        if (Validity.Problem(solid, "The solid of the mesh") is { } problem)
        {
            return problem;
        }

        double meshVolume = MeshMeasures.Of(analysis.Points, analysis.Triangles, Dimension.Volume).Mass;
        double solidVolume = MeasureOperations.VolumeOrNaN(solid, new MassOptions { Tolerance = 1e-9 });
        double allowed = slack + 1e-9 * Math.Abs(meshVolume);
        return Math.Abs(solidVolume - meshVolume) <= allowed
            ? null
            : Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The solid of the mesh encloses {solidVolume:G10} where its triangles enclose {meshVolume:G10}, more than the {allowed:G3} its merged faces' tolerances allow, so it isn't the mesh."));
    }
}

/// <summary>
/// A sound mesh's triangles grouped into flat faces (decision 2803), and the solid made of them: each face the triangles
/// joined to its largest across edges whose corners all lie within the tolerance of its plane and which face its way.
/// </summary>
internal sealed class MeshFaces
{
    private readonly List<Region> _faces = [];
    private readonly int[] _faceOf;
    private readonly double[] _points;

    /// <summary>A face: its plane (a point and unit normal), its triangles, its boundary's loops (point indices, the
    /// outer first, anticlockwise about the normal), and how far its farthest corner is from its plane.</summary>
    internal sealed record Region(double[] Origin, double[] Normal, List<int> Triangles, List<int[]> Loops, double Deviation);

    internal sealed class TooShortException(int from, int to) : Exception
    {
        public int From { get; } = from;

        public int To { get; } = to;
    }

    public int Count => _faces.Count;

    public int EdgeCount { get; private set; }

    public int VertexCount { get; private set; }

    /// <summary>The most the solid's volume may differ from the mesh's: each merged face's area times its deviation.</summary>
    public double Slack { get; private set; }

    /// <summary>How many merged faces carry a tolerance above 1e-7, and the largest.</summary>
    public int Raised { get; private set; }

    public double Largest { get; private set; }

    /// <summary>A triangle narrower than the tolerance that must be a face of its own, or null.</summary>
    public int? Narrow { get; private set; }

    // The largest coordinate, for the rounding a distance computed at it may carry
    private readonly double _scale;

    private MeshFaces(double[] points, int triangles)
    {
        _points = points;
        foreach (double x in points)
        {
            _scale = Math.Max(_scale, Math.Abs(x));
        }

        _faceOf = new int[triangles];
        Array.Fill(_faceOf, -1);
    }

    public static MeshFaces Merge(MeshAnalysis analysis, double[] tolerances)
    {
        double[] p = analysis.Points;
        int[] tri = analysis.Triangles;
        int n = tri.Length / 3;
        var faces = new MeshFaces(p, n);
        var normals = new double[3 * n];
        var areas = new double[n];
        for (int t = 0; t < n; t++)
        {
            (areas[t], normals[3 * t], normals[3 * t + 1], normals[3 * t + 2]) = Normal(p, tri, t);
        }

        // Seeds largest first, so a face's plane is its best-determined triangle's; ties by index, the same each run
        var order = new int[n];
        for (int t = 0; t < n; t++)
        {
            order[t] = t;
        }

        Array.Sort(order, (a, b) => areas[a] != areas[b] ? areas[b].CompareTo(areas[a]) : a.CompareTo(b));
        var queue = new Queue<int>();
        var region = new List<int>();
        foreach (int seed in order)
        {
            if (faces._faceOf[seed] >= 0)
            {
                continue;
            }

            double[] origin = [p[3 * tri[3 * seed]], p[3 * tri[3 * seed] + 1], p[3 * tri[3 * seed] + 2]];
            double[] normal = [normals[3 * seed], normals[3 * seed + 1], normals[3 * seed + 2]];
            int id = faces._faces.Count;
            region.Clear();
            region.Add(seed);
            faces._faceOf[seed] = id;
            double tolerance = tolerances[seed];
            if (tolerance > 0)
            {
                queue.Enqueue(seed);
                while (queue.Count > 0)
                {
                    int t = queue.Dequeue();
                    for (int k = 0; k < 3; k++)
                    {
                        int u = analysis.Twin[3 * t + k] / 3;
                        if (faces._faceOf[u] >= 0 || normal[0] * normals[3 * u] + normal[1] * normals[3 * u + 1] + normal[2] * normals[3 * u + 2] <= 0
                            || Off(p, tri, u, origin, normal) > tolerance)
                        {
                            continue;
                        }

                        faces._faceOf[u] = id;
                        region.Add(u);
                        queue.Enqueue(u);
                    }
                }
            }

            if (region.Count > 1 && Loops(faces, analysis, region, id, origin, normal) is { } loops)
            {
                double deviation = 0;
                foreach (int t in region)
                {
                    deviation = Math.Max(deviation, Off(p, tri, t, origin, normal));
                }

                double area = 0;
                foreach (int t in region)
                {
                    area += areas[t];
                }

                // The face's tolerance is its deviation, every merged corner's, those inside it too, which no vertex
                // holds once it is merged away; the volume may differ from the triangles' by its area times that
                double stated = faces.Honest(deviation);
                faces.Slack += area * stated;
                if (stated > Tolerances.Linear)
                {
                    faces.Raised++;
                    faces.Largest = Math.Max(faces.Largest, stated);
                }

                faces._faces.Add(new Region(origin, normal, [.. region], loops, deviation));
                continue;
            }

            // A region whose boundary can't be one face (it touches itself at a point, or isn't one outline with holes
            // in it) is left as its triangles, each a face: valid, only less merged
            foreach (int t in region)
            {
                faces._faceOf[t] = -1;
            }

            foreach (int t in region)
            {
                faces._faceOf[t] = faces._faces.Count;
                double[] o = [p[3 * tri[3 * t]], p[3 * tri[3 * t] + 1], p[3 * tri[3 * t] + 2]];
                double[] nn = [normals[3 * t], normals[3 * t + 1], normals[3 * t + 2]];
                faces._faces.Add(new Region(o, nn, [t], [[tri[3 * t], tri[3 * t + 1], tri[3 * t + 2]]], Off(p, tri, t, o, nn)));
                // A face narrower than the tolerance has edges within it of each other: no face can be made of it
                if (2 * areas[t] / Longest(p, tri, t) <= Tolerances.Linear && faces.Narrow is null)
                {
                    faces.Narrow = t;
                }
            }
        }

        // The solid's edges join different faces; its vertices are the loops' points
        var vertices = new HashSet<int>();
        int boundaryHalfEdges = 0;
        foreach (Region face in faces._faces)
        {
            foreach (int[] loop in face.Loops)
            {
                boundaryHalfEdges += loop.Length;
                vertices.UnionWith(loop);
            }
        }

        faces.EdgeCount = boundaryHalfEdges / 2;
        faces.VertexCount = vertices.Count;
        return faces;
    }

    /// <summary>The triangle's area and unit normal, from the two sides at its corner opposite its longest side.</summary>
    private static (double Area, double X, double Y, double Z) Normal(double[] p, int[] tri, int t)
    {
        int a = tri[3 * t], b = tri[3 * t + 1], c = tri[3 * t + 2];
        double ab = Distance2(p, a, b), bc = Distance2(p, b, c), ca = Distance2(p, c, a);
        // The corner opposite the longest side, its two sides taken in the triangle's winding
        (int o, int x, int y) = ab >= bc && ab >= ca ? (c, a, b) : bc >= ca ? (a, b, c) : (b, c, a);
        double ux = p[3 * x] - p[3 * o], uy = p[3 * x + 1] - p[3 * o + 1], uz = p[3 * x + 2] - p[3 * o + 2];
        double vx = p[3 * y] - p[3 * o], vy = p[3 * y + 1] - p[3 * o + 1], vz = p[3 * y + 2] - p[3 * o + 2];
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        double length = Math.Sqrt(nx * nx + ny * ny + nz * nz);
        return length > 0 ? (0.5 * length, nx / length, ny / length, nz / length) : (0, 0, 0, 0);
    }

    private static double Distance2(double[] p, int a, int b)
    {
        double dx = p[3 * a] - p[3 * b], dy = p[3 * a + 1] - p[3 * b + 1], dz = p[3 * a + 2] - p[3 * b + 2];
        return dx * dx + dy * dy + dz * dz;
    }

    private static double Longest(double[] p, int[] tri, int t) =>
        Math.Sqrt(Math.Max(Distance2(p, tri[3 * t], tri[3 * t + 1]), Math.Max(Distance2(p, tri[3 * t + 1], tri[3 * t + 2]), Distance2(p, tri[3 * t + 2], tri[3 * t]))));

    private static double Off(double[] p, int point, double[] origin, double[] normal) =>
        Math.Abs((p[3 * point] - origin[0]) * normal[0] + (p[3 * point + 1] - origin[1]) * normal[1] + (p[3 * point + 2] - origin[2]) * normal[2]);

    private static double Off(double[] p, int[] tri, int t, double[] origin, double[] normal) =>
        Math.Max(Off(p, tri[3 * t], origin, normal), Math.Max(Off(p, tri[3 * t + 1], origin, normal), Off(p, tri[3 * t + 2], origin, normal)));

    /// <summary>
    /// The loops bounding a region, the outer first: null where it touches itself at a point or isn't one outline
    /// (anticlockwise about the normal) round holes (clockwise).
    /// </summary>
    private static List<int[]>? Loops(MeshFaces faces, MeshAnalysis analysis, List<int> region, int id, double[] origin, double[] normal)
    {
        int[] tri = analysis.Triangles;
        var from = new Dictionary<int, int>();
        foreach (int t in region)
        {
            for (int k = 0; k < 3; k++)
            {
                int h = 3 * t + k;
                if (faces._faceOf[analysis.Twin[h] / 3] == id)
                {
                    continue;
                }

                if (!from.TryAdd(tri[h], h))
                {
                    return null;
                }
            }
        }

        var loops = new List<int[]>();
        var used = new HashSet<int>();
        int outer = -1;
        // Started from the least half-edge of each loop, so the loops come in the same order each run
        var starts = from.Values.ToList();
        starts.Sort();
        foreach (int start in starts)
        {
            if (used.Contains(start))
            {
                continue;
            }

            var loop = new List<int>();
            for (int h = start; used.Add(h);)
            {
                loop.Add(tri[h]);
                int end = tri[h - h % 3 + (h % 3 + 1) % 3];
                if (!from.TryGetValue(end, out h))
                {
                    return null;
                }
            }

            double area = Area(faces._points, loop, origin, normal);
            if (area > 0)
            {
                if (outer >= 0)
                {
                    return null;
                }

                outer = loops.Count;
            }

            loops.Add([.. loop]);
        }

        if (outer < 0 || used.Count != from.Count)
        {
            return null;
        }

        (loops[0], loops[outer]) = (loops[outer], loops[0]);
        return loops;
    }

    // The loop's area about the normal (Newell), positive where it runs anticlockwise
    private static double Area(double[] p, List<int> loop, double[] origin, double[] normal)
    {
        double sx = 0, sy = 0, sz = 0;
        for (int i = 0; i < loop.Count; i++)
        {
            int a = loop[i], b = loop[(i + 1) % loop.Count];
            double ax = p[3 * a] - origin[0], ay = p[3 * a + 1] - origin[1], az = p[3 * a + 2] - origin[2];
            double bx = p[3 * b] - origin[0], by = p[3 * b + 1] - origin[1], bz = p[3 * b + 2] - origin[2];
            sx += ay * bz - az * by;
            sy += az * bx - ax * bz;
            sz += ax * by - ay * bx;
        }

        return 0.5 * (sx * normal[0] + sy * normal[1] + sz * normal[2]);
    }

    /// <summary>
    /// The solid of the faces: a vertex for each loop point, its tolerance its distance from the planes of the faces it
    /// bounds (at least 1e-7); a straight edge for each pair of points next to each other on a loop, shared by the two
    /// faces, its tolerance the larger of its ends' distances from both planes (a line is no further from a plane than
    /// its ends); each face on its plane; a shell for each piece, a solid for each outer one with its cavities.
    /// </summary>
    public Shape Build(MeshAnalysis analysis, bool carryTolerances = true)
    {
        double[] p = _points;
        // Each point's distance from the planes of its faces, as its tolerance must hold it
        var off = new Dictionary<int, double>();
        foreach (Region face in _faces)
        {
            foreach (int[] loop in face.Loops)
            {
                foreach (int v in loop)
                {
                    double d = Off(p, v, face.Origin, face.Normal);
                    off[v] = off.TryGetValue(v, out double known) ? Math.Max(known, d) : d;
                }
            }
        }

        var builder = new BrepBuilder();
        var vertices = new Dictionary<int, Vertex>();
        // Keyed by the two points as a pair: a long of both would hash as their exclusive or, which collides for neighbours
        var edges = new Dictionary<(int, int), Edge>();
        var edgeTolerance = new Dictionary<(int, int), double>();
        // An edge's tolerance from both its faces: its ends' largest distance from either plane
        foreach (Region face in _faces)
        {
            foreach (int[] loop in face.Loops)
            {
                for (int i = 0; i < loop.Length; i++)
                {
                    int a = loop[i], b = loop[(i + 1) % loop.Length];
                    var key = (Math.Min(a, b), Math.Max(a, b));
                    // An edge of a face holds the face's tolerance, as OCCT's rule has it (a vertex's, an edge's, a face's)
                    double d = Math.Max(face.Deviation, Math.Max(Off(p, a, face.Origin, face.Normal), Off(p, b, face.Origin, face.Normal)));
                    edgeTolerance[key] = edgeTolerance.TryGetValue(key, out double known) ? Math.Max(known, d) : d;
                }
            }
        }

        var vertexTolerance = new Dictionary<int, double>();
        foreach (var ((a, b), d) in edgeTolerance)
        {
            vertexTolerance[a] = Math.Max(vertexTolerance.GetValueOrDefault(a), d);
            vertexTolerance[b] = Math.Max(vertexTolerance.GetValueOrDefault(b), d);
        }

        Vertex VertexAt(int v)
        {
            if (vertices.TryGetValue(v, out Vertex made))
            {
                return made;
            }

            var vertex = new Vertex();
            builder.MakeVertex(ref vertex, new Point3D(p[3 * v], p[3 * v + 1], p[3 * v + 2]), carryTolerances ? Honest(Math.Max(off[v], vertexTolerance[v])) : Tolerances.Linear);
            vertex.TShape()!.FreezeGraph();
            return vertices[v] = vertex;
        }

        var shellFaces = new Dictionary<int, List<Shape>>();
        foreach (Region face in _faces)
        {
            var wires = new List<Wire>();
            foreach (int[] loop in face.Loops)
            {
                var wireEdges = new List<Shape>(loop.Length);
                for (int i = 0; i < loop.Length; i++)
                {
                    int a = loop[i], b = loop[(i + 1) % loop.Length];
                    var key = (Math.Min(a, b), Math.Max(a, b));
                    if (!edges.TryGetValue(key, out Edge edge))
                    {
                        var maker = new MakeEdge(VertexAt(Math.Min(a, b)), VertexAt(Math.Max(a, b)));
                        if (!maker.IsDone)
                        {
                            throw new TooShortException(Math.Min(a, b), Math.Max(a, b));
                        }

                        // Taken before it is frozen, so its tolerance can be set, then frozen as a maker's edge is
                        edge = ShapeCasts.Edge(maker.InternalShape());
                        builder.UpdateEdge(edge, carryTolerances ? Honest(edgeTolerance[key]) : Tolerances.Linear);
                        edge.TShape()!.FreezeGraph();
                        edges[key] = edge;
                    }

                    wireEdges.Add(a < b ? edge : edge.Reversed());
                }

                wires.Add(Builder.MakeWire(wireEdges));
            }

            var plane = new Plane3D(new Point3D(face.Origin[0], face.Origin[1], face.Origin[2]), new Direction3D(face.Normal[0], face.Normal[1], face.Normal[2]));
            // The outline runs as given: OCCT's check of which side is inside can misjudge a thin face near its plane
            var maker2 = new MakeFace(plane, wires[0], inside: false);
            for (int i = 1; i < wires.Count && maker2.IsDone; i++)
            {
                maker2.Add(wires[i]);
            }

            if (!maker2.IsDone)
            {
                throw new InvalidOperationException("A face of the mesh's solid couldn't be made on its plane.");
            }

            int piece = analysis.Piece[face.Triangles[0]];
            if (!shellFaces.TryGetValue(piece, out var list))
            {
                shellFaces[piece] = list = [];
            }

            // The face's tolerance, set before it is frozen, holds every merged corner's distance from its plane
            Kerf.Topology.Face made = ShapeCasts.Face(maker2.InternalShape());
            if (carryTolerances)
            {
                builder.UpdateFace(made, Honest(face.Deviation));
            }

            made.TShape()!.FreezeGraph();
            list.Add(made);
        }


        // A solid for each outer piece (an even depth), its cavities (an odd depth, inside it) with it
        var depth = new int[analysis.Parent.Length];
        for (int k = 0; k < depth.Length; k++)
        {
            for (int up = analysis.Parent[k]; up >= 0; up = analysis.Parent[up])
            {
                depth[k]++;
            }
        }

        var solids = new List<Shape>();
        for (int k = 0; k < depth.Length; k++)
        {
            if (depth[k] % 2 != 0)
            {
                continue;
            }

            var solid = new MakeSolid();
            solid.Add(Builder.MakeShell(shellFaces[k]));
            for (int c = 0; c < depth.Length; c++)
            {
                if (analysis.Parent[c] == k && depth[c] % 2 == 1)
                {
                    solid.Add(Builder.MakeShell(shellFaces[c]));
                }
            }

            if (!solid.IsDone)
            {
                throw new InvalidOperationException("The mesh's solid couldn't be made of its shells.");
            }

            solids.Add(solid.Solid());
        }

        return solids.Count == 1 ? solids[0] : Builder.MakeCompound(solids);
    }

    // A distance as a tolerance: at least Kerf's, and a little over the distance as computed, so the check (which
    // computes it again its own way) can't find it a rounding past (decision 2803)
    internal double Honest(double distance) => Math.Max(Tolerances.Linear, distance * (1 + 1e-6) + 1e-15 * _scale);
}

public sealed partial class TriangleMesh
{
    // The mesh of mesh-only faces, kept with the first face's data (which never changes) for as long as it lives, so a
    // mesh measured or cut again isn't checked again: keyed by every face's data, placement and orientation as last asked
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<TShape, Kept> Remembered = new();

    // The precision floor of a face's data, as the reader that made it said (decision 2803): kept apart from placement
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<TShape, System.Runtime.CompilerServices.StrongBox<double>> Floors = new();

    private readonly record struct FaceKey(TShape Data, Transform3D Placement, Orientation Orientation);

    private sealed record Kept(FaceKey[] Faces, TriangleMesh Mesh);

    private static FaceKey KeyOf(Face face)
    {
        Tool.Triangulation(face, out Placement location);
        return new FaceKey(face.TShape()!, location.Transform, face.Orientation);
    }

    /// <summary>Kept for the face <see cref="ToFace"/> made, as it is: the same mesh, its precision floor with it, comes back.</summary>
    private void Remember(Face face)
    {
        Remembered.AddOrUpdate(face.TShape()!, new Kept([KeyOf(face)], this));
        Floors.AddOrUpdate(face.TShape()!, new System.Runtime.CompilerServices.StrongBox<double>(PrecisionFloor));
    }

    /// <summary>
    /// The triangles of a shape made of mesh-only faces alone (faces holding triangles and no surface, as
    /// <see cref="ToFace"/> and the STL and glTF readers give), placed and wound to face as the faces do, all of them one
    /// mesh however many faces they are split over; null for any other shape. <see cref="MeshParts.Of"/> finds the mesh
    /// in a shape that holds other things too.
    /// </summary>
    public static TriangleMesh? Of(Shape shape) =>
        MeshParts.Of(shape) is { Meshes.Length: > 0, Remainder.IsDefault: true, Problem: null } parts
            ? parts.Meshes.Length == 1 ? parts.Meshes[0] : Gathered(parts.MeshFaces)
            : null;

    private int _closes;

    /// <summary>Whether the triangles close on their own: every edge of exactly two triangles, points one where equal.</summary>
    internal bool ClosesAlone
    {
        get
        {
            // 0 not yet known, 1 closed, 2 open: worked out once, as the mesh never changes
            if (Volatile.Read(ref _closes) == 0)
            {
                Volatile.Write(ref _closes, MeshAnalysis.Closes(_positions, _corners) ? 1 : 2);
            }

            return _closes == 1;
        }
    }

    /// <summary>
    /// One mesh of mesh-only faces, placed as each is: kept for the same faces placed the same way; its precision floor
    /// the largest of its faces' readers'.
    /// </summary>
    internal static TriangleMesh? Gathered(IReadOnlyList<Face> faces)
    {
        FaceKey[] keys = [.. faces.Select(KeyOf)];
        if (Remembered.TryGetValue(keys[0].Data, out Kept? kept) && kept.Faces.AsSpan().SequenceEqual(keys))
        {
            return kept.Mesh;
        }

        TriangleMesh? mesh = faces.Count == 1 ? Single(faces[0], keys[0]) : Units(faces);
        if (mesh is not null)
        {
            Remembered.AddOrUpdate(keys[0].Data, new Kept(keys, mesh));
        }

        return mesh;
    }

    // One face's triangles, placed, with its file's floor
    private static TriangleMesh? Single(Face face, FaceKey key)
    {
        TriangleMesh? mesh = FromMeshOnlyShape(face, out _, out _);
        double floor = Floors.TryGetValue(key.Data, out var known) ? known.Value : 0;
        return mesh is null || floor == 0 ? mesh : new TriangleMesh(mesh._positions, mesh._corners, check: false) { PrecisionFloor = floor };
    }

    /// <summary>
    /// Several faces' triangles as one mesh of units (decision 2811): each face that closes alone a unit of its own, and
    /// the faces open alone gathered into one unit, so a mesh split over faces or glTF primitives is joined where its
    /// points are equal, while faces that close alone share nothing with the others however they lie. Each unit keeps its
    /// file's floor.
    /// </summary>
    private static TriangleMesh? Units(IReadOnlyList<Face> faces)
    {
        var closed = new List<TriangleMesh>();
        var open = new List<TriangleMesh>();
        foreach (Face face in faces)
        {
            if (Gathered([face]) is not { } alone)
            {
                continue;
            }

            (alone.ClosesAlone ? closed : open).Add(alone);
        }

        var positions = new List<double>();
        var corners = new List<int>();
        var starts = new List<int>();
        var floors = new List<double>();
        void Add(IEnumerable<TriangleMesh> unit)
        {
            starts.Add(corners.Count / 3);
            double floor = 0;
            foreach (TriangleMesh mesh in unit)
            {
                int first = positions.Count / 3;
                positions.AddRange(mesh._positions);
                corners.AddRange(mesh._corners.Select(c => c + first));
                floor = Math.Max(floor, mesh.PrecisionFloor);
            }

            floors.Add(floor);
        }

        foreach (TriangleMesh mesh in closed)
        {
            Add([mesh]);
        }

        if (open.Count > 0)
        {
            Add(open);
        }

        return corners.Count == 0 ? null : new TriangleMesh([.. positions], [.. corners], check: false)
        {
            PrecisionFloor = floors.Max(),
            UnitStarts = [.. starts],
            UnitFloors = [.. floors],
        };
    }

    internal static bool IsMeshOnly(Face face) => Tool.Surface(face, out _) is null && Tool.Triangulation(face, out _) is { TriangleCount: > 0 };


    /// <summary>Whether a shape holds a mesh-only face anywhere (a face of triangles with no surface).</summary>
    internal static bool HasMeshOnlyFace(in Shape shape)
    {
        for (var exp = new Explorer(shape, ShapeKind.Face); exp.More(); exp.Next())
        {
            if (IsMeshOnly(ShapeCasts.Face(exp.Current())))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// The engine's properties of the triangles' area, or of the volume they enclose, for the shapes' measures; a volume
    /// of a mesh that doesn't bound one throws, carrying the first reason.
    /// </summary>
    internal Kerf.Engine.Measurement.Properties PropertiesOf(Dimension dimension)
    {
        if (dimension == Dimension.Area)
        {
            return MeshMeasures.PropertiesOf(_positions, _corners, dimension, out _);
        }

        MeshAnalysis analysis = Analysis();
        return analysis.IsSound
            ? MeshMeasures.PropertiesOf(analysis.Points, analysis.Triangles, dimension, out _)
            : throw new UnconfirmedMeasureException(analysis.Errors[0]);
    }
}

/// <summary>
/// Where a shape's meshes are (decisions 2808 and 2809): every mesh-only face in it, at any depth of
/// compounds. A face whose triangles close on their own is a mesh of its own, so two closed meshes side by side act as two
/// solids in a compound do (touching, overlapping or one inside the other, each measured alone and summed, a Boolean
/// deciding what overlaps); the faces open on their own (a mesh split over several faces or glTF primitives) are gathered
/// into one mesh, placed as each face is. The rest of the shape is beside. Every measure, box, Boolean and writer of a
/// shape asks this first, so a mesh counts by its triangles wherever it is held.
/// </summary>
public sealed record MeshParts
{
    /// <summary>The meshes: each face that closes alone, and one of the faces that don't (if any).</summary>
    public ImmutableArray<TriangleMesh> Meshes { get; init; } = [];

    /// <summary>The rest of the shape: itself where it holds no mesh, a compound of its other pieces where it does, a null
    /// shape where there are none.</summary>
    public Shape Remainder { get; init; }

    /// <summary>Why part of the shape can't be taken apart: a mesh-only face in a shell or solid beside faces with
    /// surfaces, which neither bounds alone (<c>mesh.mixed-with-faces</c>); null otherwise. Such a shape's area is still measured.</summary>
    public Diagnostic? Problem { get; init; }

    /// <summary>Whether the shape holds a mesh at all.</summary>
    public bool HasMesh => Meshes.Length > 0 || Problem is not null;

    // Every mesh-only face, for the one mesh of them all; and the shells or solids holding both kinds of face
    internal IReadOnlyList<Face> MeshFaces { get; init; } = [];

    internal IReadOnlyList<Shape> MixedShapes { get; init; } = [];

    /// <summary>The meshes in <paramref name="shape"/> and the rest of it.</summary>
    public static MeshParts Of(Shape shape)
    {
        if (shape.IsDefault || !TriangleMesh.HasMeshOnlyFace(shape))
        {
            return new MeshParts { Remainder = shape };
        }

        var faces = new List<Face>();
        var rest = new List<Shape>();
        var mixed = new List<Shape>();
        Walk(shape);
        // Every mesh face in one mesh of units (decision 2811): its shells are nested by its analysis, whether they came as
        // one face, several, glTF primitives or a mix
        var meshes = new List<TriangleMesh>();
        if (faces.Count > 0 && TriangleMesh.Gathered(faces) is { } all)
        {
            meshes.Add(all);
        }

        return new MeshParts
        {
            Meshes = [.. meshes],
            MeshFaces = faces,
            MixedShapes = mixed,
            Remainder = rest.Count switch { 0 => default, 1 => rest[0], _ => Builder.MakeCompound(rest) },
            Problem = mixed.Count == 0 ? null : Diagnostic.Error(MeshDiagnostics.MixedWithFaces,
                $"A {mixed[0].Type.ToString().ToLowerInvariant()} holds faces of triangles with no surface beside faces with surfaces: neither bounds anything alone, so it has no volume and can't be cut. Keep a mesh apart from faces with surfaces (in a compound beside them, not in their shell)."),
        };

        void Walk(Shape s)
        {
            if (s.Type is ShapeKind.Compound)
            {
                for (var children = new Iterator(s); children.More(); children.Next())
                {
                    Walk(children.Value());
                }

                return;
            }

            int meshOnly = 0, other = 0;
            for (var exp = new Explorer(s, ShapeKind.Face); exp.More(); exp.Next())
            {
                if (TriangleMesh.IsMeshOnly(ShapeCasts.Face(exp.Current())))
                {
                    meshOnly++;
                }
                else
                {
                    other++;
                }
            }

            if (meshOnly == 0)
            {
                rest.Add(s);
            }
            else if (other == 0 && !new Explorer(s, ShapeKind.Edge).More())
            {
                for (var exp = new Explorer(s, ShapeKind.Face); exp.More(); exp.Next())
                {
                    faces.Add(ShapeCasts.Face(exp.Current()));
                }
            }
            else
            {
                mixed.Add(s);
            }
        }
    }

    /// <summary>
    /// The engine's properties of the shape's area or volume: each mesh's by its triangles (a volume of one that bounds
    /// none throws, carrying why), the rest's integrated, summed. A shell holding both kinds of face has an area (its mesh
    /// faces' triangles and its other faces integrated) but no volume.
    /// </summary>
    internal Kerf.Engine.Measurement.Properties PropertiesOf(Dimension dimension, Func<Shape, Kerf.Engine.Measurement.Properties> integrate)
    {
        if (Problem is { } problem && dimension != Dimension.Area)
        {
            throw new UnconfirmedMeasureException(problem);
        }

        Kerf.Engine.Measurement.Properties? total = null;
        foreach (TriangleMesh mesh in Meshes)
        {
            Add(mesh.PropertiesOf(dimension));
        }

        foreach (Shape shape in MixedShapes)
        {
            for (var exp = new Explorer(shape, ShapeKind.Face); exp.More(); exp.Next())
            {
                Face face = ShapeCasts.Face(exp.Current());
                Add(TriangleMesh.IsMeshOnly(face) ? TriangleMesh.Gathered([face])!.PropertiesOf(dimension) : integrate(face));
            }
        }

        if (!Remainder.IsDefault)
        {
            Add(integrate(Remainder));
        }

        return total ?? new Kerf.Engine.Measurement.Properties();

        // Summed about the first part's centre (decision 83013): about the world's origin, the moments of parts far from it
        // lose their digits in the square of the distance
        void Add(Kerf.Engine.Measurement.Properties part) =>
            (total ??= new Kerf.Engine.Measurement.Properties(part.CentreOfMass())).Add(part);
    }

    /// <summary>The warnings the meshes' checks give for a volume (triangles turned round).</summary>
    internal IEnumerable<Diagnostic> VolumeWarnings() =>
        Meshes.SelectMany(m => m.Measure(Dimension.Volume).Diagnostics.Where(d => !d.IsError));

    // The solids made of a shape's meshes, kept with the shape's data (which never changes) while it lives, so a shape
    // asked again (a point classified after another) isn't made a solid again, nor its classifier: keyed by its placement
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<TShape, SolidKept> SolidsKept = new();

    private sealed record SolidKept(Transform3D Placement, Orientation Orientation, Result<Shape> Solid);

    /// <summary>
    /// <paramref name="shape"/> with its meshes made solids (<see cref="ToSolid"/>), or itself where it holds none: kept
    /// for the same shape placed the same way, so the second call gives the same solid.
    /// </summary>
    public static Result<Shape> SolidOf(Shape shape)
    {
        if (shape.IsDefault || !TriangleMesh.HasMeshOnlyFace(shape))
        {
            return shape;
        }

        TShape? data = shape.TShape();
        Transform3D placement = shape.Placement.Transform;
        if (data is not null && SolidsKept.TryGetValue(data, out SolidKept? kept) && kept.Placement.Equals(placement) && kept.Orientation == shape.Orientation)
        {
            return kept.Solid;
        }

        Result<Shape> solid = Of(shape).ToSolid();
        if (data is not null)
        {
            SolidsKept.AddOrUpdate(data, new SolidKept(placement, shape.Orientation, solid));
        }

        return solid;
    }

    /// <summary>
    /// The shape as Booleans, distances, classification and STEP take it: each mesh made the solid it bounds
    /// (<see cref="TriangleMesh.ToSolid"/>), beside the rest, with the meshes' warnings; or the failure saying why one
    /// bounds none, with its own code. A shape with no mesh is itself.
    /// </summary>
    public Result<Shape> ToSolid()
    {
        if (Problem is { } problem)
        {
            return Result<Shape>.Failure(problem);
        }

        if (Meshes.Length == 0)
        {
            return Remainder;
        }

        var pieces = new List<Shape>();
        var warnings = new List<Diagnostic>();
        foreach (TriangleMesh mesh in Meshes)
        {
            Result<Shape> solid = mesh.ToSolid();
            if (!solid.TryGetValue(out Shape made))
            {
                return solid;
            }

            warnings.AddRange(solid.Diagnostics);
            pieces.Add(made);
        }

        if (!Remainder.IsDefault)
        {
            pieces.Insert(0, Remainder);
        }

        return Result<Shape>.Success(pieces.Count == 1 ? pieces[0] : Builder.MakeCompound(pieces), [.. warnings]);
    }
}
