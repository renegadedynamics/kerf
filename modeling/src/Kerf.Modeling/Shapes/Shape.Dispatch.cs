namespace Kerf.Modeling;

// What was virtual on the old shape classes: the one member, deciding by the kind of shape held. An object (a Part, a Line)
// goes by what it holds, as the class it replaces did.

public static partial class ShapeExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        /// <summary>
        /// The volume of the shape: zero for shapes without one; of a compound, of the solids and shells directly in it. A mesh
        /// (an STL's triangles, anywhere in the shape) counts as the volume it encloses. Separate meshes' closed outward
        /// pieces are separate solids and their volumes sum, overlapping, apart or one inside another, as solids in a compound
        /// do (a Boolean decides what overlaps); within one mesh they are one object's, and may not overlap or nest facing the
        /// same way. Inward pieces are cavities of the smallest piece holding them. A mesh with a hole has no volume, and this
        /// throws <see cref="ModelingException"/> with <c>mesh.open</c>. A solid moved or turned (not mirrored) has its original's
        /// volume, measured once, which can differ in the last digits from measuring the copy where it is (kernel decision 3097).
        /// </summary>
        public double Volume => VolumeOf(self.AsShape());

        /// <summary>The centre of the shape, by the calculation its kind uses by default.</summary>
        public Point3D Center() => CenterOfShape(self.AsShape());

        /// <summary>
        /// The centre of the shape by a chosen calculation, or null where its kind has no centre of that kind: a solid's or a
        /// compound's <see cref="CenterOf.Geometry"/>, a shell's but by its <see cref="CenterOf.BoundingBox"/>. A vertex's is its
        /// point, whichever is asked.
        /// </summary>
        /// <exception cref="InvalidOperationException">The shape is empty.</exception>
        public Point3D? Center(CenterOf centerOf) => CenterOfShape(self.AsShape(), centerOf);

        /// <summary>
        /// Where this shape touches <paramref name="other"/> at its boundary, within <paramref name="tolerance"/>: for faces,
        /// solids and compounds. Null, the default, for the query rule's for the two together (<see cref="ModelingTolerances.Query"/>,
        /// decision 3706): 1e-6 under 1 m, 1e-9 of their size beyond.
        /// </summary>
        public ShapeList<Shape> Touch(Shape other, double? tolerance = null) =>
            TouchOf(self.AsShape(), other, tolerance ?? ToleranceSizes.Query(self.AsShape(), other));
    }

    /// <summary>The dimension of a shape's kind: for the zero of a type, the type's.</summary>
    private static int? DimOfType(Type type) =>
        type == typeof(Vertex) ? 0
        : type == typeof(Edge) || type == typeof(Wire) ? 1
        : type == typeof(Face) || type == typeof(Shell) ? 2
        : type == typeof(Solid) ? 3
        : null;

    private static double VolumeOf(Shape s)
    {
        if (TopoUtil.IsNothing(s))
            return 0.0;
        // A mesh's volume is the one its triangles enclose, or none at all where they don't close (Swarf's request 38),
        // wherever the shape holds it, beside the rest's (the kernel's decision 2808)
        if (Meshes.Parts(s) is { HasMesh: true } parts)
        {
            return Meshes.Volume(parts) + (parts.Remainder.IsDefault ? 0 : VolumeOf(parts.Remainder));
        }
        return s.Type switch
        {
            ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Wire or ShapeKind.Face => 0.0,
            ShapeKind.Shell => ((Shell)s).VolumeOfShell,
            ShapeKind.Solid => TopoUtil.KindMeasure(((Solid)s)),
            _ => CompoundExtensions.VolumeOf(s),
        };
    }

    private static Point3D CenterOfShape(Shape s)
    {
        s.NeedsGeometry("center");
        // A mesh's centre is its volume's, as a solid's is; beside other shapes, the whole's, its warnings raised
        if (Meshes.Parts(s) is { HasMesh: true } parts)
        {
            if (parts is { Meshes: [var mesh], Remainder.IsDefault: true, Problem: null })
                return Meshes.Measure(mesh, Kerf.Measurement.Dimension.Volume).CenterOfMass;
            Meshes.Volume(parts);
            return CompoundExtensions.CenterOf(s, CenterOf.Mass);
        }
        return s.Type switch
        {
            ShapeKind.Vertex => ((Vertex)s).CenterOfVertex(),
            ShapeKind.Edge => ((Edge)s).CenterOfShape1D(CenterOf.Geometry),
            ShapeKind.Wire => ((Wire)s).CenterOfShape1D(CenterOf.Geometry),
            ShapeKind.Face => ((Face)s).CenterOfFace(CenterOf.Geometry),
            ShapeKind.Shell => ((Shell)s).CenterOfShell(),
            ShapeKind.Solid => ((Solid)s).CenterOfShape3D(CenterOf.Mass),
            _ => CompoundExtensions.CenterOf(s, CenterOf.Mass),
        };
    }

    private static Point3D? CenterOfShape(Shape s, CenterOf centerOf)
    {
        if (TopoUtil.IsNothing(s))
            s.NeedsGeometry("center");
        if (Meshes.Parts(s) is { HasMesh: true })
            return centerOf == CenterOf.BoundingBox ? s.BoxWithWarnings().Center : CenterOfShape(s);
        return (s.Type, centerOf) switch
        {
            (ShapeKind.Vertex, _) => ((Vertex)s).CenterOfVertex(),
            (ShapeKind.Edge, _) => ((Edge)s).CenterOfShape1D(centerOf),
            (ShapeKind.Wire, _) => ((Wire)s).CenterOfShape1D(centerOf),
            (ShapeKind.Face, _) => ((Face)s).CenterOfFace(centerOf),
            // A solid, a compound and a shell have no geometric centre apart from their mass's or their box's
            (ShapeKind.Shell, CenterOf.BoundingBox) or (ShapeKind.Solid or ShapeKind.Compound or ShapeKind.CompositeSolid, CenterOf.BoundingBox) =>
                s.BoxWithWarnings().Center,
            (ShapeKind.Solid, CenterOf.Mass) => ((Solid)s).CenterOfShape3D(CenterOf.Mass),
            (ShapeKind.Compound or ShapeKind.CompositeSolid, CenterOf.Mass) => CompoundExtensions.CenterOf(s, CenterOf.Mass),
            _ => null,
        };
    }

    private static ShapeList<Shape> TouchOf(Shape s, Shape other, double tolerance)
    {
        if (s.IsDefault)
            return [];
        return s.Type switch
        {
            ShapeKind.Face => ((Face)s).TouchOfShape2D(other, tolerance),
            ShapeKind.Shell => ((Shell)s).TouchOfShape2D(other, tolerance),
            ShapeKind.Solid => ((Solid)s).TouchOfSolid(other, tolerance),
            ShapeKind.Compound or ShapeKind.CompositeSolid => CompoundExtensions.Touch(s, other, tolerance),
            _ => [],
        };
    }

    /// <summary>
    /// The intersection of a shape with one shape or geometry object, or null if there is none. A shape as the other is
    /// boxed as its own type, as each kind's code matches on it.
    /// </summary>
    internal static ShapeList<Shape>? IntersectOne(Shape s, object other, double tolerance, bool includeTouched)
    {
        if (TopoUtil.IsNothing(s))
            return null;
        other = other is IShape held ? TopoUtil.Typed(held.AsShape()) : other;
        return s.Type switch
        {
            ShapeKind.Vertex => ((Vertex)s).IntersectCoreOfVertex(other, tolerance, includeTouched),
            ShapeKind.Edge => ((Edge)s).IntersectCoreOfShape1D(other, tolerance, includeTouched),
            ShapeKind.Wire => ((Wire)s).IntersectCoreOfShape1D(other, tolerance, includeTouched),
            ShapeKind.Face => ((Face)s).IntersectCoreOfShape2D(other, tolerance, includeTouched),
            ShapeKind.Shell => ((Shell)s).IntersectCoreOfShape2D(other, tolerance, includeTouched),
            ShapeKind.Solid => ((Solid)s).IntersectCoreOfShape3D(other, tolerance, includeTouched),
            _ => CompoundExtensions.IntersectCore(s, other, tolerance, includeTouched),
        };
    }
}

public static partial class Shape1DExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape1D
    {
        /// <summary>The kernel's curve: an edge's <see cref="EdgeCurve"/>, or a wire's <see cref="WireCurve"/>.</summary>
        internal ShapeCurve Curve() => Dispatch(self, e => e.CurveOfEdge(), w => w.CurveOfWire());

        /// <summary>The edge (as its curve) and the kernel's curve parameter at a position, and whether that edge runs forward.</summary>
        internal (EdgeCurve Curve, double Param, bool Forward) OcctParamAt(double position, PositionMode mode = PositionMode.Parameter) =>
            Dispatch(self, e => e.OcctParamAtOfEdge(position, mode), w => w.OcctParamAtOfWire(position, mode));

        /// <summary>The kernel's curve parameter at a normalised arc-length position (0 at the start, 1 at the end).</summary>
        public double ParameterAt(double position) => Dispatch(self, e => e.ParamAtOfEdge(position), w => w.ParamAtOfWire(position));

        /// <summary>
        /// The parameter of the point on this curve closest to <paramref name="point"/>: the arc-length fraction
        /// <see cref="PositionAt"/> uses, or with <paramref name="normalize"/> false the kernel's own parameter.
        /// </summary>
        /// <remarks>Where the curve passes the point more than once, each time within <see cref="Constants.Tolerance"/> (the
        /// outline of a face that closes on itself runs along its seam both ways; a curve can cross itself), the first place as
        /// it runs. Members that take a point for the direction there, or for where a piece ends, refuse such a point instead.
        /// The start of a closed wire, which is its end too, is 0; that of a closed edge is either: 1 where the edge runs as
        /// its curve does, 0 where it is reversed. A point at an end of an edge is that end, wherever else the edge passes
        /// it.</remarks>
        public double ParameterAtPoint(Point3D point, bool normalize = true) =>
            Dispatch(self, e => e.ParamAtPointOfEdge(point, normalize), w => w.ParamAtPointOfWire(point, normalize));
    }

    /// <summary>What to do with an edge or a wire; a curve object of several pieces goes as a wire of them.</summary>
    internal static T Dispatch<TSelf, T>(TSelf self, Func<Edge, T> edge, Func<Wire, T> wire) where TSelf : IShape1D
    {
        var shape = self.AsShape();
        if (TopoUtil.IsNothing(shape))
            return self is Wire ? wire(default) : edge(default);
        return shape.Type switch
        {
            ShapeKind.Edge => edge((Edge)shape),
            ShapeKind.Wire => wire((Wire)shape),
            _ => wire(WireExtensions.MakeWireOrEmpty(shape.Edges())),
        };
    }
}
