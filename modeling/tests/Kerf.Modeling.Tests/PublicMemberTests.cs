// Kerf's question 49: every public member tested. The members no ported build123d test reaches (tools/public-members.cs
// lists them): each is called here and its result checked.
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class PublicMemberTests
{
    private static readonly Alignment MinAlign = new(Align.Minimum, Align.Minimum, Align.Minimum);

    private static double Len(Curve curve) => curve.Edges().Sum(e => e.Length);

    [Fact]
    public void Solids_keep_their_parameters()
    {
        var cone = new Cone(3, 1, 4, Angle.FromDegrees(360), Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(0)), new Alignment(Align.Center, Align.Center, Align.Minimum));
        Assert.Equal((3.0, 1.0, 4.0, 360.0), (cone.BottomRadius, cone.TopRadius, cone.Height, cone.SweepAngle.Degrees));
        Assert.Equal(new Alignment(Align.Center, Align.Center, Align.Minimum), cone.Align);
        Assert.Equal(Math.PI * 4 / 3 * (9 + 3 + 1), cone.Volume, 6);

        var cylinder = new Cylinder(2, 5);
        Assert.Equal((2.0, 5.0, 360.0), (cylinder.Radius, cylinder.Height, cylinder.SweepAngle.Degrees));
        Assert.Equal(Align.Center, cylinder.Align[0]);

        var sphere = new Sphere(2);
        Assert.Equal((2.0, -90.0, 90.0, 360.0), (sphere.Radius, sphere.MinLatitude.Degrees, sphere.MaxLatitude.Degrees, sphere.SweepAngle.Degrees));
        Assert.Equal(Align.Center, sphere.Align[0]);

        var torus = new Torus(5, 1);
        Assert.Equal((5.0, 1.0, 0.0, 360.0, 360.0),
                     (torus.MajorRadius, torus.MinorRadius, torus.MinorStartAngle.Degrees, torus.MinorEndAngle.Degrees, torus.MajorAngle.Degrees));
        Assert.Equal(Align.Center, torus.Align[0]);

        var wedge = new Wedge(10, 10, 10, (2, 2), (8, 8), Placement.Rotation(), MinAlign);
        Assert.Equal((10.0, 10.0, 10.0, (2.0, 2.0), (8.0, 8.0)), (wedge.XSize, wedge.YSize, wedge.ZSize, wedge.TopMinimum, wedge.TopMaximum));
        // The kernel's wedge with the same options, its top's corners by the same names (OPS-A, decision 3111)
        var kernel = new Part(Kerf.Construction.Primitives.Wedge(10, 10, 10, new Kerf.Construction.WedgeOptions { TopMinimum = (2, 2), TopMaximum = (8, 8) }).Value.Shape);
        Assert.Equal(kernel.Volume, new Wedge(10, 10, 10, (2, 2), (8, 8), align: Align.Minimum).Volume, 12);
        Assert.Equal(MinAlign, wedge.Align);
        Assert.True(wedge.Volume > 0);

        Point3D[] corners = [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        Assert.Equal(1.0 / 6, new ConvexPolyhedron(corners, Placement.Rotation(), MinAlign).Volume, 6);
    }

    [Fact]
    public void Holes_keep_their_parameters()
    {
        var hole = new Hole(1, 5);
        Assert.Equal(1.0, hole.Radius);
        Assert.Equal(10.0, hole.HoleDepth);   // both ways from the origin
        var bore = new CounterBoreHole(1, 2, 1, 5);
        Assert.Equal((1.0, 2.0, 1.0), (bore.Radius, bore.CounterBoreRadius, bore.CounterBoreDepth));
        Assert.Equal(5.0, bore.HoleDepth);
        var sink = new CounterSinkHole(1, 2, 5, Angle.FromDegrees(90));
        Assert.Equal((1.0, 2.0, 90.0), (sink.Radius, sink.CounterSinkRadius, sink.CounterSinkAngle.Degrees));
        Assert.Equal(5.0, sink.HoleDepth);
    }

    [Fact]
    public void Sketches_keep_their_parameters()
    {
        var rectangle = new Rectangle(4, 2);
        Assert.Equal((4.0, 2.0), (rectangle.Width, rectangle.Height));
        Assert.Equal(Align.Center, rectangle.Align[0]);
        Assert.Equal(8, rectangle.Area, 6);

        var ellipse = new Ellipse(3, 2);
        Assert.Equal((3.0, 2.0), (ellipse.XRadius, ellipse.YRadius));
        Assert.Equal(Align.Center, ellipse.Align[0]);

        var hexagon = new RegularPolygon(2, 6);
        Assert.Equal(6, hexagon.SideCount);
        Assert.Equal(2 * Math.Cos(Math.PI / 6), hexagon.Apothem, 9);
        Assert.Equal(Align.Center, hexagon.Align[0]);

        Point3D[] points = [new(0, 0, 0), new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)];
        var polygon = new Polygon(points, Angle.FromDegrees(0), MinAlign);
        Assert.Equal(4, polygon.Points.Count);
        Assert.Equal(Align.Minimum, polygon.Align[0]);
        Assert.Equal(4, new Polygon(points).Area, 6);

        var trapezoid = new Trapezoid(4, 2, Angle.FromDegrees(80));
        Assert.Equal((4.0, 2.0, 80.0, 80.0),
                     (trapezoid.Width, trapezoid.Height, trapezoid.LeftSideAngle.Degrees, trapezoid.RightSideAngle.Degrees));
        Assert.Equal(Align.Center, trapezoid.Align[0]);

        // a 3-4-5 triangle
        var triangle = new Triangle(sideA: 3, sideB: 4, sideC: 5);
        Assert.Equal((3.0, 4.0, 5.0), (triangle.SideA, triangle.SideB, triangle.SideC));
        Assert.Equal(90, triangle.AngleC.Degrees, 6);
        Assert.Equal(180, triangle.AngleA.Degrees + triangle.AngleB.Degrees + triangle.AngleC.Degrees, 6);
        Assert.Equal(6, triangle.Area, 6);
        Assert.Equal(5, (triangle.VertexA.Center() - triangle.VertexB.Center()).Magnitude, 6);
        Assert.Equal(3, (triangle.VertexB.Center() - triangle.VertexC.Center()).Magnitude, 6);

        var super = new Superellipse(4, 2, 2, 32, Angle.FromDegrees(0), new Alignment(Align.Center, Align.Center, Align.Center));
        Assert.Equal((4.0, 2.0, 2.0, 32), (super.Width, super.Height, super.Exponent, super.PointCount));
        Assert.Equal(Align.Center, super.Align[0]);
        Assert.Equal(Math.PI * 2, super.Area, 1);

        var airfoil = new Airfoil("4412", finiteTrailingEdge: true);
        Assert.Equal("4412", airfoil.Code);
        Assert.True(airfoil.FiniteTrailingEdge);
    }

    [Fact]
    public void Slots_keep_their_parameters()
    {
        var byCentres = new SlotCenterToCenter(4, 2);
        Assert.Equal((4.0, 2.0), (byCentres.CenterSeparation, byCentres.Height));
        Assert.Equal(4 * 2 + Math.PI, byCentres.Area, 6);

        Edge line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(4, 0, 0)).Value;
        var along = new SlotCurve(line, 2);
        Assert.Equal(2, along.Height);
        Assert.Equal(4, ((Edge)along.Curve).Length, 6);

        Edge arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 5), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var onArc = new SlotCurve(arc, 2);
        Assert.Equal(Math.PI * 5 / 2, ((Edge)onArc.Curve).Length, 6);

        var byPoint = new SlotCenterPoint(new Point3D(0, 0, 0), new Point3D(2, 0, 0), 2);
        Check.Near(new Point3D(2, 0, 0), byPoint.Point);
        Check.Near(new Point3D(0, 0, 0), byPoint.SlotCenter);
        Assert.Equal(2, byPoint.Height);
    }

    [Fact]
    public void Locations_list_and_keep_their_parameters()
    {
        var grid = new GridPlacements(2, 3, 2, 2);
        Assert.Equal((2.0, 3.0, 2, 2), (grid.XSpacing, grid.YSpacing, grid.XCount, grid.YCount));
        Assert.Equal(Align.Center, grid.Align[0]);
        Check.Near(new Point3D(1, 1.5, 0), grid.Maximum);
        Assert.Equal(4, grid.Count);
        Assert.Equal(4, grid.Placements.Count);
        Assert.Equal(grid.Placements[0], grid[0]);

        var hex = new HexPlacements(2, 2, 2, false, new Alignment(Align.Center, Align.Center, Align.Center));
        Assert.Equal((2, 2, false), (hex.XCount, hex.YCount, hex.IsRadiusToCorners));
        Assert.Equal(2, hex.Radius);
        Assert.Equal(2, hex.Apothem, 9);
        Assert.Equal(4 / Math.Cos(Math.PI / 6), hex.Diagonal, 9);
        Assert.Equal(Align.Center, hex.Align[0]);

        Check.Near(new Vector3D(0, 1, 0), Axis3D.Through(Placement.Identity.Frame.Origin, Placement.Identity.Frame.YDirection).Direction);
        Assert.Equal(Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)).Orientation, Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)).Orientation);
    }

    [Fact]
    public void Values_compare_and_take_apart()
    {
        (double r, double g, double b, double a) = Color.Rgb(0.1, 0.2, 0.3, 0.4);
        Assert.Equal(0.3, b, 6);
        Assert.Equal((0.1, 0.2, 0.4), (Math.Round(r, 6), Math.Round(g, 6), Math.Round(a, 6)));
        Assert.True(Color.Rgb(0.1, 0.2, 0.3) == Color.Rgb(0.1, 0.2, 0.3));
        Assert.True(Color.Rgb(0.1, 0.2, 0.3) != Color.Rgb(0.3, 0.2, 0.1));
        Assert.Equal(Color.Rgb(0.1, 0.2, 0.3).GetHashCode(), Color.Rgb(0.1, 0.2, 0.3).GetHashCode());

        Assert.True(Axis3D.XAxis != Axis3D.YAxis);
        Assert.True(Frame3D.XY == Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)));
        Assert.True(Frame3D.XY != Frame3D.XZ);
        Assert.True(Frame3D.XY.Equals((object)Frame3D.XY));
        Assert.Equal(Frame3D.XY.Origin.Z, new CoordinateSystem(Frame3D.XY).Origin.Z, 9);
        Assert.Equal(5, Frame3D.XY.PlacementTo(Frame3D.XY.Offset(5)).Origin.ToVector().Magnitude, 9);

        var (x, y, z) = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3));
        Assert.Equal((1.0, 2.0, 3.0), (x, y, z));

        Assert.Equal(["µm", "mm", "cm", "m", "in", "ft"],
                     new[] { LengthUnit.Micrometer, LengthUnit.Millimeter, LengthUnit.Centimeter, LengthUnit.Meter, LengthUnit.Inch, LengthUnit.Foot }.Select(u => u.Symbol()));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => ((LengthUnit)999).Symbol());
        Assert.Equal([1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], new GeneralTransform3D().TransposedList());
        Assert.True(new MeshOptions { LinearDeflection = 0.1, AngularDeflection = Angle.FromRadians(0.2) } with { IsRelative = true, LinearDeflection = 0.3, AngularDeflection = Angle.FromRadians(0.4) } is { IsRelative: true, LinearDeflection: 0.3, AngularDeflection: { Radians: 0.4 } });

        BoundingBox box = new Box(2, 2, 2).Bounds().Value;
        Assert.Equal(1, box.Maximum.X, 9);

        var selector = new Selector(ShapeKind.Face, [new Selector.ParallelTo(Axis3D.XAxis)]);
        Assert.True(selector.Equals((object)new Selector(ShapeKind.Face, [new Selector.ParallelTo(Axis3D.XAxis)])));
        Assert.False(selector.Equals((object)new Selector(ShapeKind.Edge, [new Selector.ParallelTo(Axis3D.XAxis)])));

        var faces = new Box(1, 1, 1).Faces();
        Assert.Equal(faces.GetHashCode(), faces.GetHashCode());
        Assert.StartsWith("modeling.", ModelingDiagnostics.LoftFailed.Value, StringComparison.Ordinal);
        Assert.StartsWith("modeling.", ModelingDiagnostics.SplineFailed.Value, StringComparison.Ordinal);
        Assert.StartsWith("modeling.", ModelingDiagnostics.ThickenFailed.Value, StringComparison.Ordinal);
    }

    [Fact]
    public void Curves_combine()
    {
        var curve = new Curve([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value]);
        var cutter = new Box(2, 2, 2);
        Assert.Equal(2, Len(curve.Intersect([cutter.Moved(Placement.At(new Point3D(5, 0, 0)))]).Value), 6);
        Assert.Equal(8, Len(curve.Subtract([cutter.Moved(Placement.At(new Point3D(5, 0, 0)))]).Value), 6);
        Assert.Equal(1, Len(curve & cutter), 6);
        Assert.Equal(9, Len(curve - cutter), 6);
        Assert.Equal(9, Len(curve - new Shape[] { cutter }), 6);
    }

    [Fact]
    public void Parts_and_sketches_combine()
    {
        var box = new Box(2, 2, 2);
        Part part = box;
        Assert.Equal(4, part.Intersect([new Box(2, 2, 1).Moved(Placement.At(new Point3D(0, 0, 0)))]).Value.Volume, 6);
        Assert.Equal(4, (part & new Shape[] { new Box(2, 2, 1) }).Volume, 6);
        Assert.Equal(4, ((Shape)part & new Shape[] { new Box(2, 2, 1) }).Volume, 6);

        Sketch sketch = new Rectangle(4, 4);
        Assert.Equal(4, sketch.Intersect([new Rectangle(2, 2)]).Value.Area, 6);
        Assert.Equal(12, sketch.Subtract([new Rectangle(2, 2)]).Value.Area, 6);
        Assert.Equal(4, (sketch & new Shape[] { new Rectangle(2, 2) }).Area, 6);
    }

    [Fact]
    public void Operations_accept_their_other_forms()
    {
        var box = new Box(2, 2, 2);
        Face square = new Rectangle(2, 2).Faces()[0];

        var target = new Box(10, 10, 1).Moved(Placement.At(new Point3D(0, 0, 5)));
        Assert.Equal(4 * 4.5, Extrude([square], Until.Next, target).Value.Volume, 3);

        var curve = new Curve([global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(3, 0, 0)).Value]);
        Assert.Equal(-3, Mirror(curve, Frame3D.YZ).Bounds().Value.Minimum.X, 6);
        Assert.Equal(2, Len(Split(curve, Frame3D.XZ.Offset(10), Keep.Bottom).Value), 6);
        Assert.True(Offset(curve, 1, new ModelOffsetOptions { Closed = false }).IsSuccess);

        Face cutter = new Rectangle(20, 20).Faces()[0];
        Assert.Equal(4, Split((Shape)box, cutter, Keep.Top).Value.Volume, 6);
        Assert.Equal(2, Len(Split(new Curve([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 2)).Value]), cutter, Keep.Top).Value), 6);
        Sketch vertical = Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * (Sketch)new Rectangle(2, 2);
        Assert.Equal(2, Split(vertical, Frame3D.XY, Keep.Top).Value.Area, 6);
        Assert.Equal(2, Split(vertical, cutter, Keep.Top).Value.Area, 6);

        Edge path = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 4)).Value;
        Assert.Equal(4 * 4, Sweep((Shape)new Rectangle(2, 2), path, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(1, 0, 0)) }).Value.Shape.Volume, 3);
        Assert.Equal(2 * 4, Sweep(new Curve([global::Kerf.Construction.ShapeFactory.Line(new Point3D(-1, 0, 0), new Point3D(1, 0, 0)).Value]), path).Value.Shape.Area, 3);

        Check.Near(new Point3D(1, 1, 0), ProjectPoints([global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 5))], Frame3D.XY)[0]);
        Frame3D projected = ProjectWorkplane(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 0, 0)), new Vector3D(0, 0, 1), 5);
        Assert.Equal(5, projected.Origin.Z, 6);
        Assert.True(ConvexHull(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value).Value.Area > 12);

        Part flat = box;
        // The rectangle's own vertex: another copy's left the corner as it was, and now fails (Swarf's request 14)
        Sketch corner = new Rectangle(2, 2);
        Assert.Equal(4 - 0.04 + Math.PI * 0.01, Fillet(corner, [corner.Vertices()[0]], 0.2).Value.Area, 6);
        Assert.Equal(8, flat.Volume, 6);

        var thicken = new ModelThickenOptions { Clean = true, NormalOverride = new Vector3D(0, 0, 1) };
        Assert.Equal(4, Thicken(square, 1, thicken).Value.Volume, 6);

        Assert.Equal(4, Kerf.Measurement.MeasureOperations.IntegrateArea(OneD.OffsetFace(square, 0.1)).Value, 6);
    }

    [Fact]
    public void Shapes_answer_their_other_questions()
    {
        var box = new Box(2, 2, 2);
        Check.Near(new Point3D(0, 0, 0), box.Center(CenterOf.BoundingBox)!.Value);

        var neighbor = box.Moved(Placement.At(new Point3D(2, 0, 0)));
        Assert.NotEmpty(box.Touch(neighbor));
        // a shape that isn't a compound
        Face side = box.Faces()[0];
        Assert.Equal(side.Center(), side.Center(CenterOf.Mass)!.Value);
        Assert.Empty(side.Touch(side.Moved(Placement.At(new Point3D(100, 0, 0)))));
        // what the base class answers: no choice of centre, nothing touched
        var vertex = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3));
        Assert.Equal(vertex.Center(), vertex.Center(CenterOf.Mass));   // a vertex's centre is its point, whichever is asked
        Assert.Empty(vertex.Touch(box));


        Assert.Equal(new Box(1, 1, 1).Volume, Enumerable.Single(new[] { Frame3D.XY } * new Box(1, 1, 1)).Volume, 6);
        Assert.True(new Box(1, 1, 1).WithForConstruction().ForConstruction);

        var edges = box.Edges();
        Assert.Equal(4, edges.NotParallelTo(Frame3D.XY).Count);
        Assert.True(box.Faces().OrderByDescending(Axis3D.ZAxis)[0].Center().Z > 0);

        // A sheet of one face, sewn (Shell.MakeSheet, decision 3045), then cut
        var sheet = Kerf.Modeling.Operations.Sew([new Rectangle(4, 4).Faces()[0]]).Value.Shells()[0];
        Assert.Equal(16, sheet.Area, 6);
        Assert.True(sheet.CutSheet([new Box(2, 2, 2)]).Area < 16);

        Assert.True(box.Triangulate(0.1).NodeCount >= 8);
        Assert.NotNull(Kerf.Modeling.Operations.Fillet(box, box.Edges(), 0.1).Value.History?.ToHistory());
    }

    [Fact]
    public void Faces_project_along_a_path()
    {
        // onto a flat side, reached from a circle around the box (on a curved surface the projection is a shell, which
        // ProjectFaces doesn't handle yet)
        var box = new Box(10, 10, 10);
        Edge path = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 20)).Value;
        Face square = new Rectangle(1, 1).Faces()[0];
        Face projected = Assert.Single(box.ProjectFaces([square], path));
        Assert.Equal(1, projected.Area, 3);
        Assert.Equal(5, projected.Center().X, 3);
        Assert.Single(box.ProjectFaces(Compound.Create(((IEnumerable<Face>)[square]).Select(shape => ((IShape)shape).AsShape())), path));
    }

    [Fact]
    public void Paths_and_exchange_take_the_file_forms()
    {
        var folder = Path.Combine(Path.GetTempPath(), "kerf-public-members-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(folder);
        try
        {
            var box = new Box(2, 2, 2);
            string stl = Path.Combine(folder, "box.stl");
            Assert.True(Exporters3D.ExportStl(box, stl).IsSuccess);
            Assert.Equal(2, Importers.ImportStl(stl).Value.Bounds().Value.Size.X, 6);

            string gltf = Path.Combine(folder, "box.glb");
            Assert.True(Exporters3D.ExportGltf(box, gltf, new GltfWriteOptions { Binary = true }).IsSuccess);
            Assert.Equal(2, Importers.ImportGltf(gltf).Value.Bounds().Value.Size.X, 6);

            string threeMf = Path.Combine(folder, "box.3mf");
            Assert.True(Exporters3D.ExportThreeMf(box, threeMf).IsSuccess);
            Assert.True(new FileInfo(threeMf).Length > 0);
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }

    [Fact]
    public void Arcs_and_constrained_lines_read_back()
    {
        var arc = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 2, Angle.FromDegrees(90));
        Check.Near(new Point3D(0, 2, 0), arc.Center);
        Assert.True((arc.End - new Point3D(2, 2, 0)).Magnitude < 1e-6);

        Edge circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(3, 0, 0)), 1)).Value;
        var lines = new ConstrainedLines(new Tangent(circle, Tangency.Any), Axis3D.XAxis, Angle.FromDegrees(45), null);
        Assert.NotEmpty(lines.Edges());
        Assert.Equal(Axis3D.XAxis, new Tangent(Axis3D.XAxis, Tangency.Any).Axis);
    }
}
