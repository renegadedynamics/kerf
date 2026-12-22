using Kerf.Measurement;
using Kerf.Meshing;

namespace Kerf.Modeling;

/// <summary>
/// A mesh in the modelling layer (Swarf's request 38; the kernel's decisions 2803 to 2807): a shape of mesh-only faces,
/// as <c>ImportStl</c> gives, is measured by its triangles and cut, joined and intersected as the solid they bound. The
/// kernel's checks refuse a mesh that bounds none, and its warnings (triangles turned round) are raised with their codes,
/// so they reach the Result of the operation or measure that met them.
/// </summary>
internal static class Meshes
{
    /// <summary>The triangles of a shape of mesh-only faces alone, or null for any other shape.</summary>
    internal static TriangleMesh? Of(Shape shape) => shape.IsDefault ? null : TriangleMesh.Of(shape);

    /// <summary>Where a shape's mesh is, at any depth, and the rest of it (the kernel's one resolver, decision 2808).</summary>
    internal static MeshParts Parts(Shape shape) => MeshParts.Of(shape);

    /// <summary>
    /// The shape as a Boolean takes it: every mesh in it, at any depth, the solid it bounds, beside the rest; any other
    /// shape as it is.
    /// </summary>
    /// <exception cref="ModelingException">A mesh in it bounds no solid: its <c>mesh.*</c> code says why.</exception>
    internal static Shape AsSolid(Shape shape)
    {
        if (shape.IsDefault || !Parts(shape).HasMesh)
            return shape;
        // Kept for the same shape, so the same mesh asked again isn't made a solid again
        return Failures.Get(MeshParts.SolidOf(shape), () => "the mesh's solid (as Operations.MeshToSolid makes it)");
    }

    /// <summary>A mesh's area, or the volume it encloses, with its centre and inertia.</summary>
    /// <exception cref="ModelingException">A volume of a mesh that bounds none (<c>mesh.open</c>, …).</exception>
    internal static MassProperties Measure(TriangleMesh mesh, Dimension dimension) =>
        Failures.Get(mesh.Measure(dimension), () => dimension == Dimension.Volume ? "volume" : "area");

    /// <summary>
    /// The volume a shape's meshes enclose, summed, their warnings raised; a failure where one bounds none or can't be
    /// taken apart from its shell.
    /// </summary>
    internal static double Volume(MeshParts parts)
    {
        if (parts.Problem is { } problem)
            throw Failures.In("volume", Failures.Failed([problem]));
        return parts.Meshes.Sum(m => Measure(m, Dimension.Volume).Mass);
    }
}

public static partial class Operations
{
    /// <summary>
    /// The solid a closed mesh bounds (<c>ImportStl</c>'s, or any shape of mesh-only faces), its flat triangles merged into
    /// faces, as the kernel's <c>TriangleMesh.ToSolid</c> makes it: what a Boolean with the mesh makes of it, kept to cut
    /// or join again without making it again.
    /// </summary>
    /// <param name="mesh">The mesh.</param>
    /// <param name="options">How flat a face is, and the most memory the solid may take; by default the mesh's own planar
    /// tolerance and a gibibyte (about 500,000 faces).</param>
    /// <returns>
    /// The part, with the warnings <c>mesh.flipped</c> and <c>mesh.inside-out</c> where triangles were turned round; or the
    /// failure saying why there is no solid: <c>mesh.open</c>, <c>mesh.non-manifold</c>, <c>mesh.non-orientable</c>,
    /// <c>mesh.degenerate</c>, <c>mesh.self-intersecting</c> or <c>mesh.limit-exceeded</c>.
    /// </returns>
    /// <exception cref="ArgumentException"><paramref name="mesh"/> isn't a mesh: it has a face with a surface, or edges.</exception>
    public static Result<Part> MeshToSolid(IShape mesh, MeshSolidOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(mesh);
        // One step: the mesh read and the part made inside it, so the part carries the step's warnings and the mesh's
        // earlier ones (decision 3032)
        return Failures.Try(() =>
        {
            var solids = SolidsOf(mesh, options);
            var shape = solids.Length == 1 ? (Shape)solids[0].Solid : TopoUtil.MakeCompoundOf(solids.Select(s => s.Solid));
            return mesh is ModelShape model ? new Part(shape, model.Label, model.Color) : new Part(shape);
        });
    }

    /// <summary>
    /// The solids a mesh's meshes bound, each with what merging its flat triangles did (the kernel's <c>MeshSolid</c>:
    /// the planar tolerance, the largest tolerance a merged face was given and how many carry more than 1e-7), whether or
    /// not that passed <see cref="MeshSolidOptions.MergeWarningThreshold"/> and was warned of (decision 2809).
    /// </summary>
    /// <returns>One for each mesh (one, of all the shape's mesh faces, its shells nested: decision 2811),
    /// with their warnings; or the failure saying why one bounds none.</returns>
    /// <exception cref="ArgumentException"><paramref name="mesh"/> isn't a mesh: it has a face with a surface, or edges.</exception>
    public static Result<System.Collections.Immutable.ImmutableArray<MeshSolid>> MeshToSolids(IShape mesh, MeshSolidOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(mesh);
        return Failures.Try(() => SolidsOf(mesh, options));
    }

    // The solids of a mesh's meshes, in the step running
    private static System.Collections.Immutable.ImmutableArray<MeshSolid> SolidsOf(IShape mesh, MeshSolidOptions? options)
    {
        var parts = Meshes.Parts(mesh.AsShape());
        if (parts is not { Meshes.Length: > 0, Remainder.IsDefault: true, Problem: null })
            throw new LayerArgumentException("The shape isn't a mesh: only faces of triangles with no surface, as ImportStl gives, make a solid this way.", nameof(mesh));
        // Each mesh its own solid, as in every other operation (the kernel's decisions 2809 and 2810)
        return [.. parts.Meshes.Select(m => Failures.Get(m.MakeSolid(options), () => "the mesh's solid"))];
    }
}
