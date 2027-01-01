using System.Collections.Immutable;
using Kerf.Meshing;

namespace Kerf.Modeling;

/// <summary>
/// The modelling layer's additions to the kernel's <see cref="MeshOptions"/>, the tolerances to triangulate with: the distance between the mesh and the surface to aim for (<see cref="MeshOptions.LinearDeflection"/>,
/// in the model's units, or relative to each edge's size with <see cref="MeshOptions.IsRelative"/>) and the largest angle between
/// neighbouring facets (<see cref="MeshOptions.AngularDeflection"/>, in radians).
/// </summary>
/// <remarks>
/// At an absolute deflection the mesh keeps within <see cref="MeshOptions.LinearDeflection"/> of every kind of surface, measured from the
/// surface over <c>data/occ</c>, spheres, tori, cylinders, cones and Bento's examples (the kernel's decision 1954). It is
/// measured, not proved: a face the survey didn't meet could stray. Relative to each edge's size, a sphere and a torus
/// keep within the deflection worked out for each face, but for some small fillet tori, up to 1.14 times out beside a long
/// boundary edge (the kernel's decisions 2056 and 2057); other kinds keep OCCT's meshes.
/// </remarks>
public static class MeshOptionsExtensions
{
    extension(MeshOptions)
    {
        /// <summary>
        /// Tolerances in proportion to a shape: a linear deflection of <paramref name="percentOfDiagonal"/> percent of the
        /// bounding box's diagonal, so a shape of any size gets the same apparent quality. Where the shape's size isn't known
        /// (<see cref="ShapeExtensions.CheckedBounds"/>: its box was measured from a mesh, is only an enclosure, or no finite
        /// box is known to hold it), the same percentage of the measured box or the enclosure, or of its edges' extent, with the
        /// kernel's warning
        /// <c>mesh.deflection-estimated</c> saying the figure and why: inside a step that carries it (<c>Triangulate</c>, whose
        /// mesh's <see cref="ViewerMesh.Warnings"/> it is among), and asked alone, where nothing carries it, a failure it
        /// throws (decision 3031). Where neither has a size, it throws (<c>mesh.deflection-unknown</c>): give tolerances
        /// (the kernel's decision 2680).
        /// </summary>
        /// <param name="shape">The shape to be triangulated.</param>
        /// <param name="percentOfDiagonal">The linear deflection, as a percentage of the diagonal.</param>
        /// <param name="angularDeflection">The angular deflection.</param>
        /// <exception cref="InvalidOperationException">The shape's size isn't known and its edges give none
        /// (<c>mesh.deflection-unknown</c>), or, asked alone, the tolerances were estimated (<c>mesh.deflection-estimated</c>,
        /// a <see cref="ModelingException"/>).</exception>
        /// <remarks>Left null, <paramref name="angularDeflection"/> 0.2 radians (about 11.5°).</remarks>
        public static MeshOptions For(Shape shape, double percentOfDiagonal = 0.1, Angle? angularDeflection = null)
        {
            var box = shape.CheckedBox();
            // Known: today's figure, to the bit. A measured box (the kernel's decision 2798) is taken by the kernel's estimate,
            // which says so
            if (box.IsKnown && box.TryGetBox(out var known))
            {
                var diagonal = known.Diagonal;
                // A point or an empty shape has no size: any small value does
                return new MeshOptions { LinearDeflection = diagonal > Constants.Tolerance ? diagonal * percentOfDiagonal / 100 : 1e-3, AngularDeflection = Angle.FromRadians((angularDeflection?.Radians ?? 0.2)) };
            }

            // Never a figure of the whole space, nor one of a box larger than the shape unsaid
            var estimated = Failures.Get(global::Kerf.Meshing.Mesher.EstimatedDeflection(shape, box, percentOfDiagonal / 100), () => "mesh tolerances");
            return new MeshOptions { LinearDeflection = estimated, AngularDeflection = Angle.FromRadians((angularDeflection?.Radians ?? 0.2)) };
        }
    }

    /// <summary>
    /// The options as the modelling layer meshes a shape with them: none given is <c>For(shape)</c>; a tolerance left
    /// unset (null) is <c>For(shape)</c>'s, so the modelling layer's default, not the kernel's (the owner's ruling,
    /// 8 December 2026). A relative deflection must be given: the default is a distance.
    /// </summary>
    /// <exception cref="ArgumentException"><see cref="MeshOptions.IsRelative"/> is set with no
    /// <see cref="MeshOptions.LinearDeflection"/>.</exception>
    internal static MeshOptions Filled(MeshOptions? given, Shape shape)
    {
        if (given is null)
            return MeshOptions.For(shape);
        if (given.LinearDeflection is null && given.IsRelative)
            throw new LayerArgumentException("A relative deflection must be given: set LinearDeflection with IsRelative, as the default is a distance.", "tolerances");
        if (given.LinearDeflection is not null && given.AngularDeflection is not null)
            return given;
        var defaults = given.LinearDeflection is null ? MeshOptions.For(shape) : new MeshOptions { LinearDeflection = given.LinearDeflection, AngularDeflection = Angle.FromRadians(0.2) };
        return given with { LinearDeflection = defaults.LinearDeflection, AngularDeflection = given.AngularDeflection ?? defaults.AngularDeflection };
    }
}

/// <summary>
/// A shape's triangulation, for display and picking: its faces' meshes, its edges' polylines and its vertices, each in
/// the order of the shape's <c>Faces</c>, <c>Edges</c> and <c>Vertices</c>, so
/// an index picked in a viewer is the index of the face, edge or vertex. Coordinates are global (placements applied).
/// </summary>
/// <remarks>The buffers are shared, read-only slices of a few large arrays; the mesh never changes.</remarks>
public sealed class ViewerMesh
{
    internal ViewerMesh(IReadOnlyList<ViewerFaceMesh> faces, IReadOnlyList<ViewerEdgeMesh> edges, IReadOnlyList<Point3D> vertices, MeshOptions tolerances)
        => (Faces, Edges, VertexPositions, Options) = (faces, edges, vertices, tolerances);

    /// <summary>The mesh of an empty shape: no faces, edges or vertices.</summary>
    public static ViewerMesh Empty { get; } = new([], [], [], MeshOptions.Default);

    /// <summary>The faces' meshes, in the order of <c>Faces</c>.</summary>
    public IReadOnlyList<ViewerFaceMesh> Faces { get; }

    /// <summary>The edges' polylines, in the order of <c>Edges</c>: each topological edge once.</summary>
    public IReadOnlyList<ViewerEdgeMesh> Edges { get; }

    /// <summary>The vertices' positions, in the order of <c>Vertices</c>.</summary>
    public IReadOnlyList<Point3D> VertexPositions { get; }

    /// <summary>The tolerances the mesh was made with.</summary>
    public MeshOptions Options { get; }

    /// <summary>
    /// What meshing warned of (decision 3032): a face further from its surface than the deflection
    /// (<c>mesh.deflection-exceeded</c>), a mesh holding less volume than its solid (<c>mesh.volume-short</c>), tolerances
    /// estimated from a box that isn't known (<c>mesh.deflection-estimated</c>). Empty where it warned of nothing. The
    /// shape's own warnings are the shape's (<see cref="ModelShape.Warnings"/>), not the mesh's.
    /// </summary>
    public ImmutableArray<Diagnostic> Warnings { get; private init; } = [];

    /// <summary>The number of triangles in all the faces.</summary>
    public int TriangleCount => Faces.Sum(f => f.TriangleCount);

    /// <summary>The number of nodes in all the faces.</summary>
    public int NodeCount => Faces.Sum(f => f.NodeCount);

    /// <summary>
    /// Triangulates a shape. The shape isn't changed: the kernel's mesher meshes in a working overlay and reads the
    /// meshes out, so meshing is safe from any thread, on shapes that share geometry too.
    /// </summary>
    internal static ViewerMesh Of(Shape shape, MeshOptions tolerances) => Of(shape, () => tolerances);

    // The meshing a step whose warnings the mesh carries: the tolerances worked out inside it, so an estimate's warning is
    // the mesh's too
    internal static ViewerMesh Of(Shape shape, Func<MeshOptions> tolerances)
    {
        if (shape.IsEmpty)
            return Empty;
        ViewerMesh made;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            made = Failures.WarningsOnFailure(log, () => Failures.Doing(() => "triangulate", () => Mesh(shape, tolerances())));
        return log.Raised.Count == 0 ? made : new ViewerMesh(made.Faces, made.Edges, made.VertexPositions, made.Options) { Warnings = [.. log.Raised] };
    }

    private static ViewerMesh Mesh(Shape shape, MeshOptions tolerances)
    {
        // The kernel's mesher meshes in a working overlay and reads the meshes out (unit 10L3): the shape is never
        // written, and its faces, edges and vertices come in the order of Faces(), Edges() and Vertices()
        var options = tolerances with
        {
            Parallel = true,
            EdgeDeflection = tolerances.IsRelative ? MeshOptions.For(shape).LinearDeflection : tolerances.EdgeDeflection,
        };
        var mesh = Failures.Get(global::Kerf.Meshing.Mesher.Mesh(shape, options), () => "mesh");
        var faceMeshes = mesh.Faces.Select(f => new ViewerFaceMesh(f.NodePositions, f.Normals, f.Triangles, GeomTypeOf(f.Kind))).ToArray();
        var edgeMeshes = mesh.Edges.Select(e => new ViewerEdgeMesh(e.Positions, GeomTypeOf(e.Kind))).ToArray();
        return new ViewerMesh(faceMeshes, edgeMeshes, [.. shape.Vertices().Select(v => v.Point)], tolerances);
    }

    private static GeometryKind GeomTypeOf(SurfaceKind type) => ShapeExtensions.GeomTypeOf(type);

    private static GeometryKind GeomTypeOf(CurveKind type) => ShapeExtensions.GeomTypeOf(type);
}

/// <summary>
/// A face's mesh: its nodes, with the surface's normal at each (so shading is smooth), and triangles wound to face
/// out of the shape (a reversed face's are flipped).
/// </summary>
public sealed class ViewerFaceMesh
{
    internal ViewerFaceMesh(ReadOnlyMemory<float> positions, ReadOnlyMemory<float> normals, ReadOnlyMemory<int> triangles, GeometryKind type)
        => (NodePositions, Normals, Triangles, this.Kind) = (positions, normals, triangles, type);

    /// <summary>The nodes: x, y, z each.</summary>
    /// <remarks>Global coordinates in single precision, about seven digits: a kilometre (1e6 mm) from the origin they are
    /// rounded by up to 0.03 mm. For a viewer of a part far from the origin, mesh it without its placement
    /// (<c>shape.Located(new Placement())</c>) and draw the mesh at it.</remarks>
    public ReadOnlyMemory<float> NodePositions { get; }

    /// <summary>The unit normal at each node, facing out: x, y, z each.</summary>
    public ReadOnlyMemory<float> Normals { get; }

    /// <summary>The triangles: three indices each into this face's nodes, counter-clockwise seen from outside.</summary>
    public ReadOnlyMemory<int> Triangles { get; }

    /// <summary>The kind of surface: plane, cylinder, B-spline and so on.</summary>
    public GeometryKind Kind { get; }

    /// <summary>The number of nodes.</summary>
    public int NodeCount => NodePositions.Length / 3;

    /// <summary>The number of triangles.</summary>
    public int TriangleCount => Triangles.Length / 3;
}

/// <summary>
/// An edge's polyline, running the way the edge does. Where the edge bounds a face it is the face mesh's own boundary,
/// so it lies exactly on the shaded surface.
/// </summary>
public sealed class ViewerEdgeMesh
{
    internal ViewerEdgeMesh(ReadOnlyMemory<float> points, GeometryKind type) => (Positions, this.Kind) = (points, type);

    /// <summary>The points: x, y, z each.</summary>
    public ReadOnlyMemory<float> Positions { get; }

    /// <summary>The kind of curve: line, circle, B-spline and so on.</summary>
    public GeometryKind Kind { get; }

    /// <summary>The number of points.</summary>
    public int PointCount => Positions.Length / 3;
}

/// <summary>
/// A node of a shape's assembly tree, triangulated: a part with its mesh, or an assembly with its children. Placements
/// are relative to the parent. Instances of one geometry at different placements share the same
/// <see cref="ViewerMesh"/> object, made once.
/// </summary>
public sealed class MeshNode
{
    internal MeshNode(string label, Color? color, Placement placement, ViewerMesh? mesh, IReadOnlyList<MeshNode> children)
        => (Label, Color, this.Placement, Mesh, Children) = (label, color, placement, mesh, children);

    /// <summary>The shape's label.</summary>
    public string Label { get; }

    /// <summary>The shape's colour (with its alpha), if it has one.</summary>
    public Color? Color { get; }

    /// <summary>Where the node is placed in its parent.</summary>
    public Placement Placement { get; }

    /// <summary>The mesh of a part, in its own coordinates (before <see cref="Placement"/>); null for an assembly.</summary>
    public ViewerMesh? Mesh { get; }

    /// <summary>An assembly's children; empty for a part.</summary>
    public IReadOnlyList<MeshNode> Children { get; }

    /// <summary>
    /// What meshing this node warned of (decision 3032): a part's, its mesh's (<see cref="ViewerMesh.Warnings"/>); an
    /// assembly's, its children's, each once; the tree's root's also the tolerances' estimate where they were worked out
    /// from a box that isn't known (<c>mesh.deflection-estimated</c>). The shapes' own warnings are the shapes'.
    /// </summary>
    public ImmutableArray<Diagnostic> Warnings { get; private init; } = [];

    /// <summary>
    /// The tree of a shape: an assembly (a compound with <see cref="Assembly.Children"/>) gives a node per
    /// child, any other shape a part.
    /// </summary>
    internal static MeshNode Of(IShape shape, Func<MeshOptions> tolerances)
    {
        var cache = new List<(Shape Key, ViewerMesh Mesh)>();
        return Noted(() => Build(shape, tolerances(), cache));
    }

    // A node, with what was warned of while it was made
    private static MeshNode Noted(Func<MeshNode> build)
    {
        MeshNode made;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            made = Failures.WarningsOnFailure(log, build);
        return log.Raised.Count == 0 ? made : new MeshNode(made.Label, made.Color, made.Placement, made.Mesh, made.Children) { Warnings = [.. log.Raised] };
    }

    private static MeshNode Build(IShape shape, MeshOptions tolerances, List<(Shape Key, ViewerMesh Mesh)> cache)
    {
        Placement placement = shape.IsEmpty ? global::Kerf.Topology.Placement.Identity : shape.Placement;
        var model = shape as ModelShape;
        if (!shape.IsEmpty && model is Assembly { Children.Count: > 0 } assembly)
            return new MeshNode(assembly.Label, assembly.Color, placement, null,
                                [.. assembly.Children.Select(child => Noted(() => Build(child, tolerances, cache)))]);
        return new MeshNode(model?.Label ?? "", model?.Color, placement, Instance(shape.AsShape(), tolerances, cache), []);
    }

    /// <summary>The mesh of a part in its own coordinates, shared with any earlier part of the same geometry.</summary>
    private static ViewerMesh Instance(Shape shape, MeshOptions tolerances, List<(Shape Key, ViewerMesh Mesh)> cache)
    {
        if (shape.IsEmpty)
            return ViewerMesh.Empty;
        foreach (var (key, mesh) in cache)
            if (key.SharesGeometryWith(shape) && key.Orientation == shape.Orientation)
            {
                // Each instance's node says what its mesh warned of
                foreach (var warning in mesh.Warnings)
                    WarningLog.Raise(warning);
                return mesh;
            }
        var unplaced = shape.Located(new Placement());
        var made = ViewerMesh.Of(unplaced, tolerances);
        cache.Add((shape, made));
        return made;
    }
}

public static partial class ShapeExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        /// <summary>
        /// The shape's triangulation for display and picking (see <see cref="ViewerMesh"/>), with a linear deflection of
        /// <paramref name="linearDeflection"/> (relative to each edge's size if <paramref name="isRelative"/>) and an angular
        /// one of <paramref name="angularDeflection"/>. An empty shape gives an empty mesh. The shape isn't
        /// changed, and the same shape and tolerances always give the same mesh.
        /// </summary>
        /// <remarks>Left null, <paramref name="angularDeflection"/> 0.2 radians (about 11.5°).</remarks>
        public ViewerMesh Triangulate(double linearDeflection, Angle? angularDeflection = null, bool isRelative = false) =>
            ViewerMesh.Of(self.AsShape(), new MeshOptions { LinearDeflection = linearDeflection, AngularDeflection = Angle.FromRadians((angularDeflection?.Radians ?? 0.2)), IsRelative = isRelative });

        /// <summary>The shape's triangulation with the given tolerances, by default <see cref="MeshOptionsExtensions.extension(MeshOptions).For(Shape, double, Angle?)"/> it.</summary>
        public ViewerMesh Triangulate(MeshOptions? tolerances = null)
        {
            var shape = self.AsShape();
            return ViewerMesh.Of(shape, () => MeshOptionsExtensions.Filled(tolerances, shape));
        }

        /// <summary>
        /// The shape's assembly tree, triangulated (see <see cref="MeshNode"/>): labels, colors and placements, with each
        /// geometry meshed once however many instances there are. By default the tolerances are
        /// <see cref="MeshOptionsExtensions.extension(MeshOptions).For(Shape, double, Angle?)"/> the whole shape, so every part is meshed to the same quality.
        /// </summary>
        public MeshNode TriangulateTree(MeshOptions? tolerances = null) => MeshNode.Of(self, () => MeshOptionsExtensions.Filled(tolerances, self.AsShape()));
    }

}
