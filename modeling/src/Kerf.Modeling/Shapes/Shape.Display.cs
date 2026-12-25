using Kerf.Measurement;
using System.Runtime.CompilerServices;
using System.Text;

namespace Kerf.Modeling;

public static partial class ShapeExtensions
{
    private sealed record DisplayNode(string Label, string Name, long Address, string Position, List<DisplayNode> Children)
    {
        public int Height => Children.Count == 0 ? 0 : 1 + Children.Max(c => c.Height);
    }

    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        /// <summary>
        /// The internal structure of an assembly, or of a shape's topology down to <paramref name="deepestKind"/>, as an
        /// indented tree: each line the node's label and class, an identity, and its placement (an assembly) or center (a shape).
        /// </summary>
        /// <param name="deepestKind">The kind of the leaf nodes of a shape's tree.</param>
        /// <param name="showCenter">Show centers (true) or positions; by default placements for an assembly, centers for a shape.</param>
        public string ShowTopology(ShapeKind deepestKind = ShapeKind.Vertex, bool? showCenter = null)
        {
            if (!self.IsEmpty && self is Assembly { Children.Count: > 0 } assembly)
            {
                bool center = showCenter ?? false;
                return ShapeExtensions.ShowTree(ShapeExtensions.AssemblyTree(assembly, center));
            }
            bool centers = showCenter ?? true;
            return ShapeExtensions.ShowTree(ShapeExtensions.BuildTree(self.AsShape(), (deepestKind), centers, centers ? "Center" : "Position"));
        }

        /// <summary>
        /// Faces projected onto this shape along a path on it: each face is placed normal to the surface at its position
        /// along the path (from <paramref name="start"/>, by its centre's x) and projected onto the surface, so faces may
        /// distort where the surface curves.
        /// </summary>
        public ShapeList<Face> ProjectFaces(IEnumerable<Face> faces, IShape1D path, double start = 0)
        {
            var faceList = faces.ToList();
            var pathLength = path.Length;
            var shapeCenter = self.Center();
            var firstMinX = faceList[0].BoxWithWarnings().Minimum.X;
            var projected = new List<Face>();
            foreach (var face in faceList)
            {
                var box = face.BoxWithWarnings();
                var faceCenterX = (box.Minimum.X + box.Maximum.X) / 2;
                var relative = start + (faceCenterX - firstMinX) / pathLength;
                var pathPosition = path.PositionAt(relative);
                var pathTangent = path.TangentAt(relative);
                var projectionAxis = Axis3D.Through(pathPosition, shapeCenter - pathPosition);
                var (surfacePoint, surfaceNormal) = SurfaceIntersection.FindPoints(self.AsShape(), projectionAxis, Constants.Tolerance)[0];
                var normalPlane = Frame3D.At(surfacePoint, pathTangent, surfaceNormal);
                var placed = normalPlane.FromLocalCoordinates(face.Moved(global::Kerf.Topology.Placement.At(new Point3D(-faceCenterX, 0, 0))));
                // Onto a curved surface the projection may come back as a shell of several faces
                projected.AddRange(placed.ProjectToShape(self.AsShape(), surfaceNormal * -1)[0].Faces());
            }
            return new ShapeList<Face>(projected);
        }

        /// <summary>As the other forms of <c>ProjectFaces</c>.</summary>
        public ShapeList<Face> ProjectFaces(Compound faces, IShape1D path, double start = 0) => self.ProjectFaces(faces.Faces(), path, start);
    }


    // Containers first, as build123d orders the shape types
    private static readonly ShapeKind[] OrderedShapes =
    [
        ShapeKind.Compound, ShapeKind.CompositeSolid, ShapeKind.Solid,
        ShapeKind.Shell, ShapeKind.Face, ShapeKind.Wire,
        ShapeKind.Edge, ShapeKind.Vertex,
    ];

    private static DisplayNode AssemblyTree(ModelShape node, bool showCenter) => new(
        node.Label, node.GetType().Name.PadRight(9), RuntimeHelpers.GetHashCode(node),
        showCenter ? "Center" + node.Center().Describe("G6") : $"Placement({node.Placement.Origin.Describe("G6")}, {EulerDegrees(node.Placement).Describe("G6")})",
        node is Assembly assembly ? [.. assembly.Children.Select(ch => AssemblyTree(ch, showCenter))] : []);

    // A placement's turn as the tree shows it: intrinsic XYZ Euler angles in degrees
    private static Vector3D EulerDegrees(Placement placement)
    {
        var (a, b, c) = placement.ToEulerAngles();
        return new Vector3D(a.Degrees, b.Degrees, c.Degrees);
    }

    private static DisplayNode BuildTree(Shape shape, ShapeKind limit, bool showCenter, string caption)
    {
        var label = (shape.Type).ToString();
        var position = caption + (showCenter
            ? shape.BoxWithWarnings().Center.Describe("G6")
            : ShapeExtensions.PositionOf(shape).Describe("G6"));
        var children = new List<DisplayNode>();
        foreach (var child in shape.Children)
        {
            // As build123d's _build_tree, a child carries its centre whatever the root shows
            if (Array.IndexOf(ShapeExtensions.OrderedShapes, child.Type) <= Array.IndexOf(ShapeExtensions.OrderedShapes, limit))
                children.Add(ShapeExtensions.BuildTree(child, limit, true, caption));
        }
        // In place of build123d's address: a hash, which only labels the line (two shapes can share one)
        return new DisplayNode(label, "", unchecked((uint)shape.GetHashCode()), position, children);
    }

    /// <summary>The tree drawn as anytree's RenderTree does, its labels padded to a common width.</summary>
    private static string ShowTree(DisplayNode root)
    {
        // The width of each level's labels
        var sizes = new List<(int Height, int Length)>();
        void Collect(DisplayNode n)
        {
            sizes.Add((n.Height, n.Label.Length));
            n.Children.ForEach(Collect);
        }
        Collect(root);
        var maxPerLevel = Enumerable.Range(0, root.Height + 1)
            .Select(h => Math.Max(4, sizes.Where(s => s.Height == h).Select(s => s.Length).DefaultIfEmpty(0).Max())).ToList();
        maxPerLevel.Reverse();
        var width = maxPerLevel.Select((l, i) => l + i * 4).Max() + 1;

        var sb = new StringBuilder();
        void Render(DisplayNode n, string prefix, string childPrefix)
        {
            sb.Append((prefix + n.Label).PadRight(width)).Append(n.Name).Append($"at 0x{n.Address:x}, {n.Position}\n");
            for (int i = 0; i < n.Children.Count; i++)
            {
                bool last = i == n.Children.Count - 1;
                Render(n.Children[i], childPrefix + (last ? "└── " : "├── "), childPrefix + (last ? "    " : "│   "));
            }
        }
        Render(root, "", "");
        return sb.ToString();
    }
}

public static partial class Shape3DExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape3D
    {
        /// <summary>The points where an axis meets the shape's surface, nearest the axis's start first, each with the normal there.</summary>
        public IReadOnlyList<(Point3D Point, Vector3D Normal)> FindIntersectionPoints(Axis3D other, double tolerance = Constants.Tolerance) =>
            SurfaceIntersection.FindPoints(self.AsShape(), other, tolerance);
    }

}

/// <summary>The axis-surface intersection shared by faces, shells, solids and compounds (Mixin3D borrows Mixin2D's).</summary>
internal static class SurfaceIntersection
{
    internal static IReadOnlyList<(Point3D Point, Vector3D Normal)> FindPoints(Shape shape, Axis3D axis, double tolerance)
    {
        if (shape.IsEmpty)
            return [];
        var ax1 = axis;
        var line = new Line3D(ax1);
        var plane = Frame3D.Of(axis);
        var found = new List<(Face Face, Point3D Point, double Distance)>();
        foreach (var hit in MeasureOperations.Intersect(shape, in line, tolerance).ValueOrFailure())
        {
            var point = hit.Point;
            found.Add((hit.Face, point, plane.ToLocalCoordinates(point).Z));
        }
        return [.. found.OrderBy(f => f.Distance).Select(f =>
        {
            var pnt = f.Point;
            return (f.Point, TopoUtil.FaceNormalAt(f.Face, pnt));
        })];
    }
}
