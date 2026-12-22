// A file that imports the kernel's and the modelling layer's namespaces together, at the top as a user's would: question 56,
// one set of shapes. Everything here has to bind without ambiguity.
using Kerf;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class OneSetOfShapesTests
{
    [Fact]
    public void SelectionsAreTheKernelsShapes()
    {
        Part box = new Box(10, 10, 10);
        Edge edge = box.Edges().ParallelTo(Axis3D.ZAxis)[0];
        Face face = box.Faces().OrderBy(Axis3D.ZAxis).Last();
        Solid solid = box.SingleSolid();

        // The kernel's own members and the layer's conveniences, on the one value
        Assert.Equal(ShapeKind.Edge, edge.Type);
        Assert.Equal(10, edge.Length, 9);
        Assert.Equal(100, face.Area, 9);
        Assert.Equal(GeometryKind.Plane, face.GeometryKind);
        Assert.Equal(1000, solid.Volume, 6);
        Assert.Equal(12, solid.Edges().Count);
    }

    [Fact]
    public void AnObjectGoesWhereAShapeGoes()
    {
        Part box = new Box(1, 2, 3);
        Shape shape = box;
        Assert.True(shape.IsSame(box.Shape));
        Assert.Equal(6, shape.Volume, 6);
        Assert.Equal(6, box.Volume, 6);
        Assert.Equal(6, ((Solid)box.Moved(Placement.Translation(1, 0, 0)).SingleSolid()).Volume, 6);
        Assert.IsType<Box>(box.Moved(Placement.Translation(1, 0, 0)));
    }

    [Fact]
    public void ATypedShapeKeepsItsType()
    {
        Edge edge = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        Edge moved = edge.Moved(Placement.Translation(0, 0, 5));
        Edge viaOperator = Placement.Translation(0, 0, 5) * edge;
        Edge reversed = edge.Reversed();
        Assert.Equal(5, moved.Center().Z, 9);
        Assert.Equal(5, viaOperator.Center().Z, 9);
        Assert.True(reversed.IsSame(edge));
    }

    [Fact]
    public void EmptyIsTheDefaultOrAnEmptyCompound()
    {
        Assert.True(default(Solid).IsEmpty);
        Assert.True(Compound.Create(Array.Empty<Shape>()).IsEmpty);
        Assert.True(new Part().IsEmpty);
        Assert.False(new Box(1, 1, 1).IsEmpty);
    }

    [Fact]
    public void AListRemembersWhatItWasSelectedFrom()
    {
        Part box = new Box(10, 10, 10);
        var edges = box.Edges();
        Assert.Same(box, edges.Origin);

        // Every selection keeps it
        Assert.Same(box, edges.ParallelTo(Axis3D.ZAxis).Origin);
        Assert.Same(box, edges.Where(GeometryKind.Line).Origin);
        Assert.Same(box, edges.Where(e => e.Length > 1).Origin);
        Assert.Same(box, edges.OrderBy(Axis3D.ZAxis).Origin);
        Assert.Same(box, edges.OrderByDescending(ShapeKey.Length).Origin);
        Assert.Same(box, edges.GroupBy(Axis3D.ZAxis)[0].Origin);
        Assert.Same(box, edges[1..3].Origin);
        Assert.Same(box, edges.Except(edges[..1]).Origin);

        // LINQ's forms leave the list, and the origin with it
        Assert.Null(edges.Select(e => e).ToShapeList().Origin);

        // A selection through a sub-shape has that sub-shape
        Face face = box.Faces()[0];
        Assert.True(face.Edges().Origin!.AsShape().IsSame(face));
    }

    [Fact]
    public void AnOperationTakesItsTargetFromTheCaller()
    {
        // The forms that found the target from the list, which a LINQ step lost, are gone (decision 2835)
        Part box = new Box(10, 10, 10);
        var edges = box.Edges().ParallelTo(Axis3D.ZAxis);
        Part fromList = Fillet(box, edges, 1).Value;
        Part fromCaller = Fillet(box, edges.ToList(), 1).Value;
        Assert.Equal(fromList.Volume, fromCaller.Volume, 9);
        Part one = Fillet(box, [edges[0]], 1).Value;
        Assert.True(one.Volume < 1000);
    }

    [Fact]
    public void ConvexityIsAskedOfTheParent()
    {
        Part box = new Box(10, 10, 10);
        Assert.All(box.Edges(), e => Assert.Equal(Convexity.Convex, box.ConvexityOf(e)));
        Assert.Equal(12, box.Edges().Where(Convexity.Convex).Count);
        Assert.All(box.Vertices(), v => Assert.Equal(Convexity.Convex, box.ConvexityOf(v)));

        // Through a face, a vertex is a corner of that face
        Face face = box.Faces()[0];
        Assert.Equal(Convexity.Convex, box.ConvexityOf(face.Vertices()[0], through: face));
    }

    [Fact]
    public void AKernelShapeBecomesAnObjectToCarryAttributes()
    {
        var solid = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.WithLabel("brick").WithColor(new Color(1, 0, 0));
        var part = Assert.IsType<Part>(solid);
        Assert.Equal("brick", part.Label);
        Assert.Equal(new Color(1, 0, 0), part.Color);
        Assert.IsType<Sketch>(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.WithLabel("plate"));
        Assert.IsType<Curve>(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.WithLabel("line"));
        Assert.IsType<Assembly>(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).WithLabel("point"));
    }

    [Fact]
    public void AnAssemblyHoldsObjects()
    {
        var bolt = new Cylinder(1, 10).WithLabel("bolt");
        var assembly = new Assembly([bolt, global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape], "kit");
        Assert.Equal("kit", assembly.Label);
        Assert.Same(bolt, assembly.Children[0]);
        Assert.IsType<Part>(assembly.Children[1]);
        Assert.Equal(2, assembly.Shape.ChildCount);
    }

    [Fact]
    public void ALineIsACurveAndConvertsToItsEdge()
    {
        var line = new Line(new Point3D(0, 0, 0), new Point3D(3, 4, 0));
        Edge edge = line;
        Assert.Equal(5, line.Length, 9);
        Assert.Equal(5, edge.Length, 9);
        Curve joined = line + new Line(new Point3D(3, 4, 0), new Point3D(3, 0, 0));
        Assert.Equal(ShapeKind.Wire, joined.Shape.Type);
    }

    [Fact]
    public void ProjectingFacesOntoACurvedSurfaceKeepsTheirFaces()
    {
        // Unit 10P3 found an InvalidCastException here: a projection onto a curved surface can be a shell, not a face
        var cylinder = global::Kerf.Construction.Primitives.Cylinder(20, 40, Frame3D.At(new Point3D(0, 0, -20))).Value.Shape;
        var path = global::Kerf.Construction.ShapeFactory.Line(new Point3D(-20, -50, 0), new Point3D(-20, 50, 0)).Value;
        var faces = new[] { global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value };
        var projected = cylinder.ProjectFaces(faces, path, 0.5);
        Assert.NotEmpty(projected);
        Assert.All(projected, f => Assert.Equal(ShapeKind.Face, f.Type));
    }

    [Fact]
    public void AFileWithEveryNamespaceBindsTheCommonNames()
    {
        // Kerf.Geometry beside Kerf.Modeling: the objects keep the plain names, the analytic values say 3D
        Part cylinder = new Cylinder(1, 2);
        Part sphere = new Sphere(1);
        Part cone = new Cone(1, 0.5, 2);
        Part torus = new Torus(2, 0.5);
        var surface = new Cylinder3D(new CoordinateSystem(), 1);
        Assert.Equal(1, surface.Radius);
        Assert.Equal(Math.PI * 2, cylinder.Volume, 6);
        Assert.Equal(4 * Math.PI / 3, sphere.Volume, 6);
        Assert.True(cone.Volume > 0 && torus.Volume > 0);
        Assert.Equal(new Sphere3D(new CoordinateSystem(), 2).Radius, new Torus3D(new CoordinateSystem(), 2, 1).MajorRadius);
        Assert.True(new Cone3D(new CoordinateSystem(), Angle.FromRadians(0.5), 1).ReferenceRadius == 1);
        Point3D point = new(1, 2, 3);
        Tangency tangency = Tangency.Enclosing;
        Assert.Equal(1, (int)tangency);
        Assert.Equal(1, point.X);

        // Kerf.Measurement beside Kerf.Modeling: the plain names are properties
        Solid box = global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape;
        Assert.Equal(6, box.Volume, 6);
        Assert.Equal(22, box.Area, 6);
        Assert.Equal(Math.PI * 2, global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.Length, 6);
        Assert.Equal(6, box.IntegrateVolume().Value, 6);
    }

    [Fact]
    public void VolumeCountsSolidsWhereIntegratingCountsWhateverTheFacesBound()
    {
        // A face has no volume; integrating gives what its surface bounds
        Face sphereFace = global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.Faces()[0];
        Assert.Equal(0, sphereFace.Volume);
        Assert.Equal(4 * Math.PI / 3, sphereFace.IntegrateVolume().Value, 6);

        // A compound's counts the solids in it, and its loose faces not at all
        Compound mixed = Compound.Create([global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, sphereFace]);
        Assert.Equal(1, mixed.Volume, 6);
        Assert.Equal(1 + 4 * Math.PI / 3, mixed.IntegrateVolume().Value, 6);

        // The other two differ only on nothing: zero, where the kernel refuses
        Assert.Equal(0, default(Face).Area);
        Assert.Equal(0, default(Edge).Length);
        KernelAssert.Throws<ArgumentException>(() => default(Face).IntegrateArea());
        KernelAssert.Throws<ArgumentException>(() => default(Edge).IntegrateLength());
        Assert.Equal(4 * Math.PI, sphereFace.Area, 6);
        Assert.Equal(sphereFace.Area, sphereFace.IntegrateArea().Value, 12);
    }

    [Fact]
    public void IsClosedLooks()
    {
        // The trap of decision 1622: a full circle's edge, which no builder flags as closed
        Part ring = new Sphere(2) - new Box(10, 10, 1);
        Edge circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        Assert.True(circle.IsClosed);
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.IsClosed);
        Assert.Contains(ring.Edges(), e => e.IsClosed);
        Part cylinder = new Cylinder(1, 2);
        Assert.Equal(2, cylinder.Edges().Where(e => e.IsClosed && e.GeometryKind == GeometryKind.Circle).Count);

        Assert.True(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.IsClosed);
        Assert.False(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value]).Value.IsClosed);
        Assert.False(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.IsClosed);
        Assert.True(global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.Faces()[0].IsClosed);
        Assert.True(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Shells()[0].IsClosed);
        Assert.True(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.IsClosed);
        Assert.True(Compound.Create([global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).IsClosed);
        Assert.False(Compound.Create([global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value]).IsClosed);
        Assert.False(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).IsClosed);
        Assert.True(new Curve((Shape)circle).IsClosed);
        Assert.Throws<InvalidOperationException>(() => default(Edge).IsClosed);
    }

    [Fact]
    public void AStructAndAnObjectSelectAlike()
    {
        Solid solid = global::Kerf.Construction.Primitives.Sphere(1).Value.Shape;
        Part part = new Part(solid);

        // The plain names leave out a sphere's degenerate edges and return a selection, on either
        ShapeList<Edge> ofStruct = solid.Edges(), ofObject = part.Edges();
        Assert.Equal(ofObject.Count, ofStruct.Count);
        Assert.True(solid.AllEdges().Length > ofStruct.Count);
        Assert.Contains(solid.AllEdges(), e => e.IsDegenerate);
        Assert.DoesNotContain(ofStruct, e => e.IsDegenerate);
        Assert.True(ofStruct.Origin is not null);
        Assert.Equal(part.Faces().Count, solid.Faces().Count);
        Assert.Equal(part.Vertices().Count, solid.Vertices().Count);
        Assert.Equal(part.Wires().Count, solid.Wires().Count);
        Assert.Equal(part.Shells().Count, solid.Shells().Count);
        Assert.Equal(part.Solids().Count, solid.Solids().Count);

        // A shape's placement reads the same on both, and the kernel's Orientation is the enum
        Assert.Equal(part.Placement.Orientation, solid.Placement.Orientation);
        Assert.Equal(Orientation.Forward, solid.Orientation);
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.IsInfinite);
        var axis = Axis3D.Through(Point3D.Origin, new Vector3D(1, 0, 0));
        Assert.True(global::Kerf.Construction.ShapeFactory.FromCurve(new LineCurve3D(axis.Origin, axis.Direction)).Value.IsInfinite);
    }
}
