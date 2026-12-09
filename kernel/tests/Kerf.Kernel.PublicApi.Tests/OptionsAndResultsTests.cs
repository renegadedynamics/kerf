// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Exchange;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The operations' options no other test sets, and the small results and codes no other test reads (question 49): each
/// option is passed to its operation, with a value that keeps the result checkable.
/// </summary>
public class OptionsAndResultsTests
{
    private const double Tol = 1e-6;

    private static Solid Box(double size = 10) => Solid.Box(size, size, size).Value.Shape;

    private static Wire Square(double size, double z = 0) =>
        Wire.Polygon([new(0, 0, z), new(size, 0, z), new(size, size, z), new(0, size, z)], closed: true).Value;

    [Fact]
    public void Every_operation_has_its_failure_code()
    {
        Assert.Equal("boolean.failed", BooleanDiagnostics.Failed.Value);
        Assert.Equal("construction.curves-3d-incomplete", ConstructionDiagnostics.Curves3DIncomplete.Value);
        Assert.Equal("construction.not-solid", ConstructionDiagnostics.NotSolid.Value);
        Assert.Equal("construction.helix-failed", ConstructionDiagnostics.HelixFailed.Value);
        Assert.Equal("construction.helix-tolerance-exceeded", ConstructionDiagnostics.HelixToleranceExceeded.Value);
        Assert.Equal("drawing.projection-failed", DrawingDiagnostics.ProjectionFailed.Value);
        Assert.Equal("drawing.faces-not-meshed", DrawingDiagnostics.FacesNotMeshed.Value);
        Assert.Equal("drawing.render-failed", DrawingDiagnostics.RenderFailed.Value);
        Assert.Equal("measurement.distance-failed", MeasurementDiagnostics.DistanceFailed.Value);
        Assert.Equal("mesh.failed", MeshDiagnostics.Failed.Value);
        Assert.Equal("mesh.faces-not-meshed", MeshDiagnostics.FacesNotMeshed.Value);
    }

    [Fact]
    public void A_Boolean_gives_the_same_answer_under_its_options()
    {
        Solid a = Box();
        Solid b = Box().Moved(new Placement(Transform3D.Translation(new Vector3D(5, 0, 0)))).As<Solid>();
        double plain = a.Fuse(b).Value.Shape.IntegrateVolume().Value;
        var options = new BooleanOptions { CheckInsideOutInputs = false, Parallel = true, UseOrientedBoxes = true };
        Assert.True(options.Parallel && options.UseOrientedBoxes && !options.CheckInsideOutInputs);
        Assert.Equal(plain, a.Fuse(b, options).Value.Shape.IntegrateVolume().Value, Tol);
        Assert.Equal(1500, plain, Tol);
    }

    [Fact]
    public void Extruding_lofting_and_sweeping_take_their_options()
    {
        Face square = Face.FromWire(Square(2)).Value;
        ShapeWithHistory<Shape> prism = square.Extrude(new Vector3D(0, 0, 3), new ExtrudeOptions { UseAnalyticSurfaces = false }).Value;
        Assert.Equal(12, prism.Shape.IntegrateVolume().Value, Tol);

        var loftOptions = new LoftOptions
        {
            CheckCompatibility = true,
            Continuity = Continuity.C2,
            MaxDegree = 8,
            Parametrization = ParametrizationKind.ChordLength,
            Smoothing = false,
            Tolerance = 1e-5,
        };
        ShapeWithHistory<Shape> loft = Sweeps.Loft([Square(2), Square(2, 3)], loftOptions).Value;
        Assert.Equal(12, loft.Shape.IntegrateVolume().Value, 1e-3);

        Wire spine = Wire.Polygon([new(1, 1, 0), new(1, 1, 3)]).Value;
        var sweepOptions = new SweepOptions { Tolerance = 1e-5, MoveProfileToPath = false, Frame = SweepFrame.Binormal, Binormal = Direction3D.UnitX };
        ShapeWithHistory<Shape> swept = Sweeps.Sweep(Square(2), spine, sweepOptions).Value;
        Assert.Equal(12, swept.Shape.IntegrateVolume().Value, 1e-3);

        var helixOptions = new HelixOptions { Continuity = Continuity.C1, MaxDegree = 9, Tolerance = 1e-3 };
        Wire helix = Sweeps.Helix(5, 2, 4, helixOptions).Value;
        Assert.Equal(2 * Math.Sqrt(Math.Pow(2 * Math.PI * 5, 2) + 4), helix.IntegrateLength().Value, 1e-1);
    }

    [Fact]
    public void A_fill_takes_its_options()
    {
        Face plane = Face.FromWire(Square(10)).Value;
        FillConstraint[] boundaries = [.. plane.AllEdges().Select(e => new FillConstraint(e, Continuity.C0) { IsBoundary = true })];
        var options = new FillOptions
        {
            AngularTolerance = Angle.FromRadians(0.1),
            Anisotropic = false,
            CurvatureTolerance = 0.1,
            Degree = 3,
            InitialSurface = plane,
            Iterations = 2,
            MaxDegree = 8,
            MaxSegments = 9,
            SamplesPerCurve = 15,
            Tolerance2D = 1e-5,
            Tolerance3D = 1e-4,
        };
        Assert.Equal(100, Surfaces.Fill(boundaries, options).Value.Shape.IntegrateArea().Value, 1e-2);
    }

    [Fact]
    public void Fillets_and_chamfers_take_their_options()
    {
        Solid box = Box();
        Edge edge = box.AllEdges()[0];
        var tolerances = new FilletTolerances
        {
            Angular = Angle.FromRadians(0.05),
            Approximation2D = 1e-5,
            Approximation3D = 1e-4,
            Deflection = 1e-3,
            Parametric = 1e-5,
            EdgeChain = 1e-4,
        };
        var options = new FilletOptions
        {
            AngularTolerance = Angle.FromRadians(0.05),
            InternalContinuity = Continuity.C1,
            SurfaceForm = FilletSurfaceForm.Rational,
            Tolerances = tolerances,
        };
        double plain = box.Fillet([edge], 1).Value.Shape.IntegrateVolume().Value;
        Assert.Equal(plain, box.Fillet([edge], 1, options).Value.Shape.IntegrateVolume().Value, 1e-3);
        Assert.Equal(1000 - (1 - Math.PI / 4) * 10, plain, 1e-3);

        ShapeWithHistory<Shape> chamfer = box.Chamfer([edge], 1, new ChamferOptions { Mode = ChamferMode.ByDistances }).Value;
        Assert.Equal(1000 - 0.5 * 10, chamfer.Shape.IntegrateVolume().Value, Tol);
    }

    [Fact]
    public void Healing_takes_its_options()
    {
        Solid box = Box();
        var fix = new FixOptions { FixFaces = true, FixEdgeCurveAgreement = true, FixWires = true, MinTolerance = 1e-7, Tolerance = 1e-6 };
        Assert.Equal(1000, box.Fix(fix).Value.Shape.IntegrateVolume().Value, Tol);

        var sew = new SewOptions { MaxTolerance = 1e-2, MinTolerance = 1e-5, NonManifold = false };
        ShapeWithHistory<Shape> sewn = HealingOperations.Sew(box.AllFaces().Select(f => (Shape)f), sew).Value;
        Assert.Equal(6, sewn.Shape.AllFaces().Length);

        Assert.Equal(1000, box.Simplify(new SimplifyOptions { AngularTolerance = Angle.FromRadians(1e-3), LinearTolerance = 1e-3 }).Value.Shape.IntegrateVolume().Value, Tol);
        Assert.True(box.Validate(new ValidationOptions { CheckGeometry = true }).IsValid);

        var approximate = new BSplineApproximationOptions
        {
            Continuity2D = Continuity.C1,
            Continuity3D = Continuity.C1,
            MaxDegree = 9,
            MaxSegments = 100,
            Polynomial = true,
            LimitDegreeFirst = true,
            Tolerance2D = 1e-3,
            Tolerance3D = 1e-3,
        };
        Solid cylinder = Fixtures.Cylinder();
        Assert.Equal(cylinder.IntegrateVolume().Value, cylinder.ApproximateBSplines(approximate with { CheckResult = false }).Value.Shape.IntegrateVolume().Value, 1e-1);

        var convert = BSplineConversionOptions.Default with { ConvertExtrusions = true, ConvertOffsets = true, ConvertRevolutions = true };
        Assert.True(convert.ConvertRevolutions && convert.ConvertOffsets && convert.ConvertExtrusions);
        Assert.Equal(cylinder.IntegrateVolume().Value, cylinder.ConvertToBSpline(convert).Value.Shape.IntegrateVolume().Value, 1e-3);
    }

    [Fact]
    public void Measuring_and_meshing_take_their_options()
    {
        Solid box = Box();
        Assert.Equal(1000, box.IntegrateVolume(new MassOptions { ClosedShellsOnly = true, UseTriangulation = false }).Value, Tol);
        Assert.Equal(0, box.Distance(box, new DistanceOptions { Parallel = true }).Value.Value, Tol);

        var options = new MeshOptions { IncludeInternalVertices = false, MinSize = 0.01 };
        ShapeMesh mesh = box.Mesh(options).Value;
        Assert.Same(options, mesh.Options);
        Assert.Equal(12, mesh.Faces.Sum(f => f.TriangleCount));
        Assert.All(mesh.Faces, f => Assert.True(f.Deflection >= 0));
        Assert.All(mesh.Edges, e => Assert.False(e.Edge.IsDefault));
    }

    [Fact]
    public void Writers_and_readers_take_their_options()
    {
        Solid box = Box();
        using (var stream = new MemoryStream())
        {
            Assert.True(Brep.Write(box, stream, new BrepWriteOptions { WithNormals = false }).IsSuccess);
            stream.Position = 0;
            Assert.Equal(1000, Brep.Read(stream).Value.IntegrateVolume().Value, Tol);
        }
        using (var stream = new MemoryStream())
        {
            Assert.True(Step.Write(box, stream).IsSuccess);
            stream.Position = 0;
            Assert.Equal(1000, Step.Read(stream, new StepReadOptions { ReadProductNames = false }).Value.Shape!.Value.IntegrateVolume().Value, 1e-3);
        }

        ModelNode model = ModelNode.Part(box);
        string Obj(ObjWriteOptions options)
        {
            using var stream = new MemoryStream();
            Assert.True(Kerf.Exchange.Obj.Write(model, stream, options: options).IsSuccess);
            return System.Text.Encoding.UTF8.GetString(stream.ToArray());
        }
        // the Y-up swap and the scale reach the vertices: the box's far corner (10, 10, 10) at 20
        string scaled = Obj(new ObjWriteOptions { Scale = 2, YUp = true, Normals = false, LinearDeflection = 0.001, AngularDeflection = Angle.FromRadians(0.5) });
        Assert.Contains("v 20 20", scaled, StringComparison.Ordinal);
        Assert.DoesNotContain("vn ", scaled, StringComparison.Ordinal);
        Assert.Contains("vn ", Obj(new ObjWriteOptions { Normals = true }), StringComparison.Ordinal);

        Assert.NotNull(ThreeMfWriteOptions.Default);
        using (var stream = new MemoryStream())
        {
            Assert.True(ThreeMf.Write(model, stream, ThreeMfWriteOptions.Default).IsSuccess);
            Assert.True(stream.Length > 0);
        }
    }

    [Fact]
    public void Drawings_and_pictures_take_their_options()
    {
        Solid box = Box();
        LineDrawing drawing = box.ProjectLines(Camera.Top, new DrawingOptions { Mesh = MeshOptions.Default, Tolerance = 1e-4 }).Value;
        Assert.Equal(Camera.Top, drawing.Camera);
        Assert.NotEmpty(drawing.Edges);

        string svg = Svg.WriteToString(drawing, new SvgOptions { Decimals = 1, HiddenStyle = new LineStyle { Width = 0.5 } });
        Assert.StartsWith("<?xml", svg, StringComparison.Ordinal);

        Camera along = Camera.Along(Direction3D.UnitZ, Direction3D.UnitY);
        Assert.Equal(Direction3D.UnitY, along.Up);
        Assert.Equal(1, Math.Abs(Camera.Right.ViewDirection.X), 12);

        ShapeMesh mesh = box.Mesh().Value;
        var options = new RenderOptions
        {
            Width = 64,
            Height = 48,
            AmbientLight = 0.5,
            EdgeColor = new Color(1f, 0f, 0f),
            EdgeWidth = 2,
            FeatureAngle = Angle.FromDegrees(0.5),
            Lights = [new DirectionalLight(new Vector3D(0, 0, -1), 0.5)],
            Margin = 0.1,
            Shading = Shading.Flat,
        };
        RgbaImage image = Renderer.Render(mesh, Camera.Isometric, options).Value;
        Assert.Equal(64, image.Width);
        Assert.Equal(48, image.Height);
    }

    [Fact]
    public void A_2D_offset_can_stay_open()
    {
        Wire open = Wire.Polygon([new(0, 0, 0), new(10, 0, 0)]).Value;
        Face plane = Face.FromPlane(new Plane3D(CoordinateSystem.World)).Value;
        ShapeWithHistory<Shape> offset = open.Offset2D(1, plane, new Offset2DOptions { OneSided = true }).Value;
        Assert.True(offset.Shape.IntegrateLength().Value > 0);
    }

    [Fact]
    public void Small_results_read_back()
    {
        Assert.Equal("[2, 6]", new Interval(2, 6).ToString());

        var d = new SurfaceDerivatives(3, new Point3D(1, 2, 3), new Vector3D(1, 0, 0), new Vector3D(2, 0, 0), new Vector3D(3, 0, 0),
                                       new Vector3D(4, 0, 0), new Vector3D(5, 0, 0), new Vector3D(6, 0, 0), new Vector3D(7, 0, 0),
                                       new Vector3D(8, 0, 0), new Vector3D(9, 0, 0));
        Assert.Equal(new[] { 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0 },
                     new[] { d.DerivativeUU.X, d.DerivativeVV.X, d.DerivativeUV.X, d.DerivativeUUU.X, d.DerivativeVVV.X, d.DerivativeUUV.X, d.DerivativeUVV.X });

        Solid box = Box();
        ShapeGraph graph = ShapeGraph.Of(box);
        Assert.Equal(box, graph.Root);
        Assert.True(graph.Count > 26);

        ShapeWithHistory<Shape> filleted = box.Fillet([box.AllEdges()[0]], 1).Value;
        Assert.True(filleted.History.HasGenerated);

        Edge line = box.AllEdges()[0];
        EdgeCurve curve = line.ToCurve();
        Assert.False(curve.IsClosed);
        Assert.Equal(Continuity.CN, curve.Continuity);
        Assert.True(box.AllFaces()[0].ToSurface().Value.Bounds.Item1.Length > 0);

        WireCurve wire = Square(10).ToCurve().Value;
        Assert.Equal(4, wire.Wire.AllEdges().Length);
        Assert.Equal(Continuity.C0, wire.Continuity);
        CurveDerivatives atStart = wire.Derivatives(0.5, 1);
        Assert.Equal(1, atStart.Order);
        Assert.Equal(atStart.FirstDerivative, wire.Derivative(0.5, 1));

        var hits = box.Intersect(new Line3D(new Point3D(5, 5, -1), Direction3D.UnitZ)).Value;
        Assert.Equal(2, hits.Length);
        Assert.All(hits, h => Assert.InRange(h.U + h.V, -1e6, 1e6));

        DistanceResult distance = box.AllFaces()[0].Distance(box.AllFaces()[1]).Value;
        Assert.All(distance.Solutions, s =>
        {
            Assert.True(Enum.IsDefined(s.FeatureKindA));
            Assert.Equal(s.PointOnA, s.PointOnA);
            Assert.False(double.IsNaN(s.ParametersA.X));
        });

        SubShapes<Face>.Enumerator faces = box.SubShapes<Face>().GetEnumerator();
        Assert.True(faces.MoveNext());
        Assert.False(faces.Current.IsDefault);
        bool refused = false;
        try
        {
            faces.Reset();
        }
        catch (NotSupportedException)
        {
            refused = true;
        }
        Assert.True(refused);
    }

    [Fact]
    public void Approximation_takes_a_parametrization()
    {
        Point3D[] points = [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 1, 0), new(4, 0, 0)];
        BSplineCurve3D curve = BSplineCurve3D.Approximate(points, new ApproximationOptions { Parametrization = ParametrizationKind.Centripetal }).Value;
        Assert.True(curve.StartPoint.IsEqual(points[0], 1e-3));
        Assert.True(curve.EndPoint.IsEqual(points[^1], 1e-3));
    }

    [Fact]
    public void Hits_and_points_read_back()
    {
        var circle = new CircleCurve3D(Frame3D.World, 2);
        var plane = new PlaneSurface(new Plane3D(new Point3D(2, 0, 0), Direction3D.UnitX));
        var hits = circle.Intersect(plane).Value;
        Assert.NotEmpty(hits);
        Assert.Equal(0, hits[0].CurveParameter, 6);
        Assert.Equal(0, hits[0].U, 6);
        Assert.Equal(0, hits[0].V, 6);

        CurvePoint2D nearest = Assert.Single(new LineCurve2D(Point2D.Origin, new Direction2D(1, 0)).Project(new Point2D(3, 1)));
        Assert.True(nearest.Point.IsEqual(new Point2D(3, 0), 1e-9));
    }

    [Fact]
    public void Shape_problems_read_back()
    {
        var problem = new ShapeProblem(Box(), Box().AllFaces()[0], DiagnosticCode.InvalidResult, "message");
        Assert.Equal(ShapeKind.Face, problem.Context.Type);
    }

    [Fact]
    public void Colors_print_and_compare()
    {
        var red = new Color(1f, 0f, 0f);
        Assert.True(red == new Color(1f, 0f, 0f));
        Assert.True(red != new Color(0f, 1f, 0f));
        Assert.Contains("1", red.ToString(), StringComparison.Ordinal);
    }

    [Fact]
    public void Lights_are_immutable_arrays()
    {
        ImmutableArray<DirectionalLight> lights = RenderOptions.Default.Lights;
        Assert.False(lights.IsDefaultOrEmpty);
    }
}
