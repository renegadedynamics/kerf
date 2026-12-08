using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;

namespace Kerf.Modeling;

public static partial class ShapeExtensions
{
    // Any mesh on the shape is ignored, as it can affect the box, unless the shape has nothing else (faces holding only
    // triangles, as STL and glTF are read). The tolerance is accepted, as build123d accepts it, but unused.
    private static BoundingBox BoxOf(Shape shape, bool optimal)
    {
        if (shape.IsEmpty)
            return BoundingBox.Empty;
        var box = CheckedBoxOf(shape, optimal);
        if (box.IsKnown)
            return box.Box;
        // Measured from a mesh where the box asked fell back (the kernel's decision 2798): a size to within its tolerance,
        // its note (measurement.box-measured) raised each time it is asked
        if (box.Kind == ShapeBoxKind.Measured)
        {
            Warnings.Note(box.Reason!);
            return box.Box;
        }
        // The kernel's warning measurement.box-fallback, where a face is held by a coarser enclosure (decision 2977), raised
        // each time the box is asked; a box that isn't finite though no face fell back is the geometry's, and not warned of
        if (box.Reason is { } reason && reason.TryGetValue("faces", out var faces) && faces > 0)
            Warnings.Note(reason);
        var figure = Kerf.Measurement.MeasureOperations.Bounds(shape, optimal).ValueOrFailure();
        return figure.IsEmpty ? shape.Bounds(optimal: false, useTriangulation: true).ValueOrFailure() : figure;
    }

    // The box as far as it is known (the kernel's decision 2679), kept with the shape's geometry; by a mesh's triangles where
    // the shape has nothing else to bound, as BoxOf
    private static ShapeBox CheckedBoxOf(Shape shape, bool optimal)
    {
        if (shape.IsEmpty)
            return default;
        var box = Kerf.Measurement.MeasureOperations.CheckedBounds(shape, optimal);
        return box.TryGetBox(out var known) && known.IsEmpty ? shape.CheckedBounds(optimal: false, useTriangulation: true) : box;
    }

    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        // ---- Kind ----

        /// <summary>The type of the underlying curve (of an edge) or surface (of a face); <see cref="GeometryKind.Other"/> for other shapes.</summary>
        /// <exception cref="InvalidOperationException">The shape is empty.</exception>
        public GeometryKind GeomType
        {
            get
            {
                if (self.IsEmpty)
                    throw new InvalidOperationException("Cannot determine geometry type of an empty shape");
                switch (self.AsShape().Type)
                {
                    case ShapeKind.Edge:
                        return ShapeExtensions.GeomTypeOf(((Edge)self.AsShape()).ToCurve().Kind);
                    case ShapeKind.Face:
                        return ShapeExtensions.GeomTypeOf(((Face)self.AsShape()).ToSurface().ValueOrFailure().Kind);
                    default:
                        return GeometryKind.Other;
                }
            }
        }

        // ---- Placement ----

        /// <summary>The shape's Location.</summary>
        /// <exception cref="InvalidOperationException">The shape is empty.</exception>
        public Location Location
        {
            get
            {
                self.NeedsGeometry("location");
                return new Location(self.AsShape().Placement);
            }
        }

        /// <summary>The position part of the shape's Location.</summary>
        public Point3D Position
        {
            get
            {
                self.NeedsGeometry("position");
                return self.Location.Origin;
            }
        }

        /// <summary>The orientation part of the shape's Location, as rotations in degrees.</summary>
        public Vector3D OrientationAngles
        {
            get
            {
                self.NeedsGeometry("orientation");
                return self.Location.Orientation;
            }
        }

        // ---- Measures ----

        /// <summary>The surface area of all the faces in this shape.</summary>
        public double Area => self.IsEmpty ? 0.0 : TopoUtil.Area(self.AsShape());

        /// <summary>The inertia tensor of the shape about its centre of mass, as rows.</summary>
        public ImmutableArray<ImmutableArray<double>> MatrixOfInertia
        {
            get
            {
                if (self.IsEmpty)
                    return [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
                Span<double> m = stackalloc double[9];
                TopoUtil.MassProperties(self.AsShape(), Dimension.Volume).Inertia.CopyTo(m);
                return [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]];
            }
        }

        /// <summary>The principal axes of inertia, each with its moment.</summary>
        public IReadOnlyList<(Direction3D Axis, double Moment)> PrincipalProperties
        {
            get
            {
                self.NeedsGeometry("principal axes");
                var props = TopoUtil.MassProperties(self.AsShape(), Dimension.Volume);
                var (m1, m2, m3) = props.PrincipalMoments;
                var (a1, a2, a3) = props.PrincipalAxes;
                return [(a1, m1), (a2, m2), (a3, m3)];
            }
        }

        /// <summary>The first moments of mass (Mx, My, Mz).</summary>
        public (double Mx, double My, double Mz) StaticMoments
        {
            get
            {
                if (self.IsEmpty)
                    return (0, 0, 0);
                var moments = TopoUtil.MassProperties(self.AsShape(), Dimension.Volume).StaticMoments;
                return (moments.X, moments.Y, moments.Z);
            }
        }

        /// <summary>The radius of gyration of the shape about an axis.</summary>
        public double RadiusOfGyration(Axis axis)
        {
            self.NeedsGeometry("radius of gyration");
            var ax1 = axis.ToAxis3D();
            return TopoUtil.MassProperties(self.AsShape(), Dimension.Volume).RadiusOfGyration(ax1);
        }

        // ---- Checks ----

        /// <summary>True if OCCT finds no defect in the shape or its sub-shapes (<c>BRepCheck_Analyzer</c>).</summary>
        public bool IsValid
        {
            get
            {
                if (self.IsEmpty)
                    return true;
                return self.AsShape().Validate().IsValid;
            }
        }

        /// <summary>
        /// True if each non-degenerate edge belongs to exactly two faces and the faces are consistently oriented: the shape
        /// is watertight. Faces that overlap or cross each other in space aren't detected; use <c>IsValid</c> for that.
        /// </summary>
        public bool IsManifold
        {
            get
            {
                if (self.IsEmpty)
                    return false;
                foreach (var shape in TopoUtil.TopLevelShapes(self.AsShape()))
                {
                    // The faces each edge is used by, once per use (TopExp::MapShapesAndAncestors): a seam counts its face twice
                    var uses = new Dictionary<Shape, int>(ShapeComparer.Same);
                    foreach (var face in shape.SubShapes<Face>())
                        foreach (var e in face.SubShapes<Edge>())
                            uses[e] = uses.GetValueOrDefault(e) + 1;
                    foreach (var (e, count) in uses)
                    {
                        // A degenerate edge (a sphere's pole, a cone's apex) belongs to one face only
                        if (((Edge)e).IsDegenerate)
                            continue;
                        if (count != 2)
                            return false;
                    }
                    // In a closed shell each edge is used once in each direction
                    if (shape.MisorientedEdges(checkInternalEdges: true).Length > 0)
                        return false;
                }
                return true;
            }
        }

        // ---- Distances ----

        /// <summary>The minimal distance between this shape and another shape.</summary>
        public double DistanceTo(Shape other) => self.DistanceToWithClosestPoints(other).Distance;

        /// <summary>The minimal distance between this shape and a point.</summary>
        public double DistanceTo(Point3D point) => self.DistanceToWithClosestPoints(point).Distance;

        /// <summary>The points on this shape and another where they are closest.</summary>
        public (Point3D OnThis, Point3D OnOther) ClosestPoints(Shape other)
        {
            var (_, a, b) = self.DistanceToWithClosestPoints(other);
            return (a, b);
        }

        /// <summary>The points on this shape and at <paramref name="point"/> where they are closest.</summary>
        public (Point3D OnThis, Point3D OnOther) ClosestPoints(Point3D point)
        {
            var (_, a, b) = self.DistanceToWithClosestPoints(point);
            return (a, b);
        }

        /// <summary>The minimal distance to another shape and the points on each where it is found.</summary>
        public (double Distance, Point3D OnThis, Point3D OnOther) DistanceToWithClosestPoints(Shape other)
        {
            if (self.IsEmpty || other.IsEmpty)
                throw new InvalidOperationException("Cannot calculate distance to or from an empty shape");
            return self.DistanceToTopo(other);
        }

        /// <summary>The minimal distance to a point and the points on each where it is found.</summary>
        public (double Distance, Point3D OnThis, Point3D OnOther) DistanceToWithClosestPoints(Point3D point)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Cannot calculate distance to or from an empty shape");
            var pnt = point;
            return self.DistanceToTopo(Vertex.VertexAt(pnt));
        }

        private (double, Point3D, Point3D) DistanceToTopo(Shape other)
        {
            var distance = Failures.GetWarned(MeasureOperations.Distance(self.AsShape(), other), () => "distance");
            var nearest = distance.Solutions[0];
            return (distance.Value, nearest.PointOnA, nearest.PointOnB);
        }

        /// <summary>The minimal distances from this shape to each of <paramref name="others"/>.</summary>
        public IEnumerable<double> Distances(params IEnumerable<Shape> others)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Cannot calculate distance to or from an empty shape");
            foreach (var other in others)
            {
                if (other.IsEmpty)
                    throw new InvalidOperationException("Cannot calculate distance to or from an empty shape");
                yield return Failures.GetWarned(MeasureOperations.Distance(self.AsShape(), other), () => "distance").Value;
            }
        }

        /// <summary>The faces of this shape an axis passes through, nearest the axis's position first.</summary>
        public ShapeList<Face> FacesIntersectedByAxis(Axis axis, double tolerance = 1e-4)
        {
            if (self.IsEmpty)
                return [];
            var ax1 = axis.ToAxis3D();
            var line = new Line3D(ax1);
            var origin = axis.Origin;
            var found = new List<(Face Face, double Distance)>();
            foreach (var hit in MeasureOperations.Intersect(self.AsShape(), in line, tolerance).ValueOrFailure())
                found.Add((hit.Face, Math.Abs(origin.DistanceSquaredTo(hit.Point))));
            return new ShapeList<Face>(found.OrderBy(f => f.Distance).Select(f => (Face)(f.Face)));
        }

        // ---- Meshing ----

        /// <summary>A triangulated approximation: the vertices and the triangles as index triples into them.</summary>
        /// <remarks>Left null, <paramref name="angularDeflection"/> 0.1 radians (about 5.7°).</remarks>
        public (IReadOnlyList<Point3D> Vertices, IReadOnlyList<(int, int, int)> Triangles) Tessellate(double linearDeflection, Angle? angularDeflection = null)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Cannot tessellate an empty shape");
            // The kernel's mesher leaves the shape alone and hands the meshes back (unit 10L3)
            var options = new MeshOptions { LinearDeflection = linearDeflection, AngularDeflection = Angle.FromRadians((angularDeflection?.Radians ?? 0.1)), IsRelative = true, Parallel = true };
            var mesh = Failures.GetWarnedWithCodes(self.AsShape().Mesh(options), () => "tessellate");
            var meshes = new Dictionary<Shape, global::Kerf.Meshing.FaceMesh>(ShapeComparer.Same);
            foreach (var faceMesh in mesh.Faces)
                meshes.TryAdd(faceMesh.Face, faceMesh);
            var vertices = new List<Point3D>();
            var triangles = new List<(int, int, int)>();
            int offset = 0;
            foreach (var face in self.Faces())
            {
                if (!meshes.TryGetValue(face, out var faceMesh) || faceMesh.TriangleCount == 0)
                    continue;
                bool reverse = face.Orientation == Orientation.Reversed;
                // The mesh's triangles follow the surface's normal, flipped again by a mirroring placement: this follows the face
                bool mirrored = faceMesh.Face.Placement.Transform.IsNegative;
                var nodes = faceMesh.ToNodeArray();
                foreach (var node in nodes)
                    vertices.Add(new Point3D(node.X, node.Y, node.Z));
                foreach (var t in faceMesh.ToTriangleArray())
                {
                    int a = t.A + offset, b = t.B + offset, c = t.C + offset;
                    triangles.Add(mirrored ? (a, c, b) : (a, b, c));
                }
                offset += nodes.Length;
            }
            return (vertices, triangles);
        }
    }

    // The boxes only on the modelling layer's own shapes: on the kernel's value shapes the kernel's MeasureOperations
    // members are the ones, so code with both namespaces in scope has one Bounds to call (review 1 of R1)
    // The modelling layer's boxes for its own code on any shape (the kernel's value shapes too), with the measured
    // fallback and its warnings as Bounds and CheckedBounds give them on a ModelShape; internal, so a consumer's
    // solid.Bounds() is the kernel's alone
    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        internal BoundingBox BoxWithWarnings(bool optimal = true) => BoxOf(self.AsShape(), optimal);

        internal ShapeBox CheckedBox(bool optimal = true) => CheckedBoxOf(self.AsShape(), optimal);

        internal OrientedBox OrientedBoxOf() => self.IsEmpty ? Kerf.Geometry.OrientedBox.Empty : Kerf.Measurement.MeasureOperations.OrientedBounds(self.AsShape()).ValueOrFailure();
    }

    extension(ModelShape self)
    {
        // ---- Bounding boxes ----

        /// <summary>
        /// The modelling layer's form of the kernel's <c>MeasureOperations.Bounds</c>: the same box, tight unless
        /// <paramref name="optimal"/> is false, plus the measured fallback and the warnings below; a mesh is bounded only
        /// for a shape with no geometry to bound, and an empty shape gives the empty box. (One method for both layers
        /// waits on shapes carrying their own warnings, the unit after R1 that does so.) Where a face's surface couldn't be evaluated where the box reads
        /// it, the box is measured from a fine mesh of that face (the kernel's decision 2798), a size to within a tolerance,
        /// and the kernel's note <c>measurement.box-measured</c> is raised (<see cref="Warnings"/>), each time it is asked;
        /// where it can't be measured (the mesh fails, or can't keep to its deflection) it holds that face by a coarser
        /// enclosure, and <c>measurement.box-fallback</c> is raised. A figure even where the box isn't known (the whole space,
        /// ±1e100, or a box larger than the shape): <see cref="CheckedBounds"/> says which.
        /// </summary>
        /// <remarks>Measuring meshes the faces that fell back, once for a shape's geometry (a fraction of a second for a
        /// face, up to seconds for one whose mesh is then refused), and so can be cancelled by the ambient cancellation, which
        /// a box read never could before.</remarks>
        /// <exception cref="OperationCanceledException">The ambient operation was cancelled while the box was measured.</exception>
        public BoundingBox Bounds(bool optimal = true) => BoxOf(self.Shape, optimal);

        /// <summary>
        /// This shape's box as far as it is known (the kernel's <see cref="ShapeBox"/>, decision 2679), tight unless
        /// <paramref name="optimal"/> is false: <see cref="ShapeBoxKind.Known"/>, the box <see cref="Bounds"/> gives;
        /// <see cref="ShapeBoxKind.Measured"/>, measured from a fine mesh where the box asked fell back, a size to within its
        /// <see cref="ShapeBox.Tolerance"/>, which <see cref="Bounds"/> gives with its note (decision 2798); only an
        /// <see cref="ShapeBoxKind.Enclosure"/>, a finite box holding it but larger by an amount not known (a face held by a
        /// coarser enclosure than asked); or <see cref="ShapeBoxKind.Unknown"/>, where no finite box is known to hold it (a
        /// damaged face, a spline continued through a zero of its weight, an unbounded face), with the reason. Its size where
        /// it isn't known throws (<c>measurement.box-unknown</c>): an unknown box is never a figure.
        /// </summary>
        /// <remarks>
        /// Worked out once for the shape's geometry at its placement and kept with it, so a part asked again, or a moved copy
        /// moved back, isn't bounded again; safe between threads. It raises nothing into <see cref="Warnings"/>: the reason
        /// is in the value, for every reader alike. An empty shape's box is known and empty.
        /// </remarks>
        public ShapeBox CheckedBounds(bool optimal = true) => CheckedBoxOf(self.Shape, optimal);

        /// <summary>The smallest box in any orientation containing this shape.</summary>
        public OrientedBox OrientedBounds()
        {
            return self.IsEmpty ? Kerf.Geometry.OrientedBox.Empty : Kerf.Measurement.MeasureOperations.OrientedBounds(self.Shape).ValueOrFailure();
        }
    }

    extension(Shape)
    {

        /// <summary>The centre of several shapes, weighted by their volume (mass) or by their bounding boxes.</summary>
        /// <exception cref="ArgumentException"><see cref="CenterOf.Geometry"/> isn't implemented.</exception>
        public static Point3D CombinedCenter<T>(IEnumerable<T> shapes, CenterOf centerOf = CenterOf.Mass) where T : IShape
        {
            var list = shapes.ToList();
            switch (centerOf)
            {
                case CenterOf.Mass:
                {
                    var totalMass = list.Sum(o => TopoUtil.KindMeasure(o));
                    // A shape with no centre of mass (a shell) has no volume to weigh it by either
                    var sum = list.Select(o => (o.Center(CenterOf.Mass) ?? o.Center()).ToVector() * TopoUtil.KindMeasure(o)).Aggregate((a, b) => a + b);
                    return (sum * (1.0 / totalMass)).ToPoint();
                }
                case CenterOf.BoundingBox:
                {
                    var sum = list.Select(o => o.BoxWithWarnings().Center.ToVector()).Aggregate((a, b) => a + b);
                    return (sum * (1.0 / list.Count)).ToPoint();
                }
                default:
                    throw new ArgumentException("CenterOf.Geometry not implemented");
            }
        }
    }


    /// <summary>The geometry type of a kind of curve.</summary>
    internal static GeometryKind GeomTypeOf(CurveKind type) => type switch
    {
        CurveKind.Line => GeometryKind.Line,
        CurveKind.Circle => GeometryKind.Circle,
        CurveKind.Ellipse => GeometryKind.Ellipse,
        CurveKind.Hyperbola => GeometryKind.Hyperbola,
        CurveKind.Parabola => GeometryKind.Parabola,
        CurveKind.BezierCurve => GeometryKind.Bezier,
        CurveKind.BSplineCurve => GeometryKind.BSpline,
        CurveKind.OffsetCurve => GeometryKind.Offset,
        _ => GeometryKind.Other,
    };

    /// <summary>The geometry type of a kind of surface.</summary>
    internal static GeometryKind GeomTypeOf(SurfaceKind type) => type switch
    {
        SurfaceKind.Plane => GeometryKind.Plane,
        SurfaceKind.Cylinder => GeometryKind.Cylinder,
        SurfaceKind.Cone => GeometryKind.Cone,
        SurfaceKind.Sphere => GeometryKind.Sphere,
        SurfaceKind.Torus => GeometryKind.Torus,
        SurfaceKind.BezierSurface => GeometryKind.Bezier,
        SurfaceKind.BSplineSurface => GeometryKind.BSpline,
        SurfaceKind.SurfaceOfRevolution => GeometryKind.Revolution,
        SurfaceKind.SurfaceOfExtrusion => GeometryKind.Extrusion,
        SurfaceKind.OffsetSurface => GeometryKind.Offset,
        _ => GeometryKind.Other,
    };

    /// <summary>The mass properties for the shape's kind (length, area or volume); null for a vertex, which has none.</summary>
    internal static MassProperties? MassPropertiesOf(Shape shape) => TopoUtil.ShapeTypeOf(shape) switch
    {
        ShapeKind.Vertex => null,
        ShapeKind.Edge or ShapeKind.Wire => TopoUtil.MassOf(shape, Dimension.Length),
        ShapeKind.Face or ShapeKind.Shell => TopoUtil.MassProperties(shape, Dimension.Area),
        _ => TopoUtil.MassProperties(shape, Dimension.Volume),
    };
}
