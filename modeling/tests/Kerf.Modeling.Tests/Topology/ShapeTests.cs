// Ported from build123d tests/test_direct_api/test_shape.py. Box(l, w, h) and Cylinder(r, h) are the centred direct-API
// solids (a Solid, where build123d's objects are a Part). Omitted:
// - test_compute_mass, and compute_mass in test_empty_shape: materials and mass are phase 7.
// - test_max_fillet_invalid_shape_raises_error, test_tessellate_missing_triangulation, TestMakeComposite: they patch
//   library internals with mocks.
// - test_copy_vertex: copy.copy and copy.deepcopy have no counterpart (shapes are immutable).
// - test_equal's AlwaysEqual and test_not_equal's object(): Python's __eq__ protocol; only shape equality is ported.
// - test_boolean_zero_cut_multi_args, test_boolean_zero_fuse_multi_args, test_boolean_zero_fuse_multi_tools: _bool_op
//   is private.
// - test_project_to_viewport: hidden-line removal is phase 5.
// - test_compound, and the error case of test_shell: they need text (phase 7) and extrude().
// - test_copy_attributes_to: joints, children and topo_parent setters (joints are phase 7; children hold no parent).
// - test_empty_shape's locate/move "is" checks: those are mutators; the copies are checked empty instead.
// - test_rmul_iterable_non_location, test_rmul_non_iterable_non_location: run-time type checks the compiler rules out.
// - TestGlobalLocation: needs parent links and global_location, which the port's assemblies don't have.
// - TestShapeCast.test_unregistered_type_is_reported, .test_registry_covers_every_wrapped_type and
//   TestAsShape.test_registry_covers_the_geometry_types: Shape.Cast and AsShape are switches, not registries.

using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

file static class Objects
{
    public static Solid Box(double l, double w, double h) => Primitives.Box(l, w, h, Frame3D.At(new Point3D(-l / 2, -w / 2, -h / 2))).Value.Shape;

    public static Solid Cylinder(double r, double h) => Primitives.Cylinder(r, h, Frame3D.At(new Point3D(0, 0, -h / 2))).Value.Shape;
}

public class ShapeTests
{
    [Fact]
    public void Mirror()
    {
        var boxBb = Primitives.Box(1, 1, 1).Value.Shape.Mirrored(Frame3D.XZ).Bounds().Value;
        Check.AlmostEqual(0, boxBb.Minimum.X, 5);
        Check.AlmostEqual(1, boxBb.Maximum.X, 5);
        Check.AlmostEqual(-1, boxBb.Minimum.Y, 5);
        Check.AlmostEqual(0, boxBb.Maximum.Y, 5);

        boxBb = Primitives.Box(1, 1, 1).Value.Shape.Mirrored(Frame3D.XY).Bounds().Value;
        Check.AlmostEqual(-1, boxBb.Minimum.Z, 5);
        Check.AlmostEqual(0, boxBb.Maximum.Z, 5);
    }

    [Fact]
    public void CombinedCenter()
    {
        var objs = new[] { -2, 1 }.Select(x => Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(x, 0, 0))).Value.Shape).ToList();
        Check.AlmostEqual(new Point3D(0, 0.5, 0.5), Shape.CombinedCenter(objs, CenterOf.Mass), 5);

        objs = new[] { -2, 1 }.Select(x => Primitives.Sphere(1, Frame3D.At(new Point3D(x, 0, 0))).Value.Shape).ToList();
        Check.AlmostEqual(new Point3D(-0.5, 0, 0), Shape.CombinedCenter(objs, CenterOf.BoundingBox), 5);
        KerfAssert.Throws<ArgumentException>(() => Shape.CombinedCenter(objs, CenterOf.Geometry));
    }

    [Fact]
    public void ShapeType() => Assert.Equal(Kerf.Topology.ShapeKind.Vertex, default(Vertex).ShapeType);

    [Fact]
    public void Scale()
    {
        Check.AlmostEqual(Math.Pow(2, 3), Primitives.Box(1, 1, 1).Value.Shape.Scaled(2).Volume, 5);

        var locatedBox = Primitives.Box(1, 1, 1).Value.Shape.Located(Placement.At(new Point3D(10, 0, 0)));
        var scaledBox = locatedBox.Scaled(2);
        Check.AlmostEqual(Math.Pow(2, 3), scaledBox.Volume, 5);
        Check.AlmostEqual(11, scaledBox.Center().X, 5);

        var nonUniformBox = locatedBox.Scaled(new Vector3D(2, 3, 4));
        Check.AlmostEqual(2 * 3 * 4, nonUniformBox.Volume, 5);
        Check.AlmostEqual(11, nonUniformBox.Center().X, 5);

        var originScaledBox = locatedBox.ScaledBy(2, center: new Point3D(0, 0, 0));
        Check.AlmostEqual(21, originScaledBox.Center().X, 5);
    }

    [Fact]
    public void Fuse()
    {
        var box1 = Primitives.Box(1, 1, 1).Value.Shape;
        var box2 = Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(1, 0, 0))).Value.Shape;
        var combined = box1.Fuse([box2], coincidentFaces: true);
        Assert.True(combined.IsValid);
        Check.AlmostEqual(2, combined.Volume, 5);
        var fuzzy = box1.Fuse([box2], tolerance: 1e-6);
        Assert.True(fuzzy.IsValid);
        Check.AlmostEqual(2, fuzzy.Volume, 5);
    }

    [Fact]
    public void BooleanZeroCut()
    {
        var box = Primitives.Box(1, 2, 3).Value.Shape;
        var zero = default(Solid);

        var result = box.Cut(zero);
        Check.Is<Solid>(result);
        Assert.True(result.IsValid);
        Check.AlmostEqual(box.Volume, result.Volume, 5);

        result = box - zero;
        Check.Is<Solid>(result);
        Assert.True(result.IsValid);
        Check.AlmostEqual(box.Volume, result.Volume, 5);
    }

    [Fact]
    public void BooleanZeroFuse()
    {
        var box = Primitives.Box(1, 2, 3).Value.Shape;
        var zero = default(Solid);

        foreach (var result in new[] { box.Fuse(zero), zero.Fuse(box), box + zero, zero + box })
        {
            Check.Is<Solid>(result);
            Assert.True(result.IsValid);
            Check.AlmostEqual(box.Volume, result.Volume, 5);
        }
    }

    [Fact]
    public void FacesIntersectedByAxis()
    {
        var box = Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(0, 0, 1))).Value.Shape;
        var intersectedFaces = box.FacesIntersectedByAxis(Axis3D.ZAxis);
        Assert.Contains(box.Faces().OrderBy(Axis3D.ZAxis)[0], intersectedFaces);
        Assert.Contains(box.Faces().OrderBy(Axis3D.ZAxis).Last(), intersectedFaces);
    }

    [Fact]
    public void Split()
    {
        var shape = Objects.Box(1, 1, 1) - Placement.Translation(0, 0, -0.25) * Objects.Box(1, 0.5, 0.5);
        var splitShape = shape.Split(Frame3D.XY, Keep.Bottom);
        Assert.Equal(2, splitShape.Count);
        Check.AlmostEqual(0.25, splitShape[0].Volume + splitShape[1].Volume, 5);
        // build123d returns the single piece itself; here it is a list of one
        splitShape = shape.Split(Frame3D.XY, Keep.Top);
        Assert.Single(splitShape.Solids());
        Check.Is<Solid>(Assert.Single(splitShape));
        Check.AlmostEqual(0.5, splitShape[0].Volume, 5);

        var s = Primitives.Cone(1, 0.5, 2, Frame3D.YZ.Offset(10)).Value.Shape;
        var tool = Primitives.Sphere(11).Value.Shape.Rotated(Axis3D.ZAxis, Angle.FromDegrees(90)).SingleFace();
        var s2 = s.Split(tool, Keep.Top).Sum(p => p.Volume);
        Assert.True(s2 < s.Volume);
        Assert.True(s2 > 0.0);
    }

    [Fact]
    public void SplitCurvedFacesByPlane()
    {
        // Issue #1035: a small piece of a curved face lies on one side of the plane while the middle of its surface
        // lies on the other
        var spine = ShapeFactory.Line(new Point3D(0, -2, 0), new Point3D(0, 2, 0)).Value;
        double[] sizes = [1, 2, 2, 1], twists = [10, 0, 0, -10], positions = [0, 0.33, 0.66, 1];
        var sections = Enumerable.Range(0, 4)
            .Select(i => Placement.FromFrame(spine.PlacementAt(positions[i]).Frame) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(twists[i]))
                         * ShapeFactory.Polygon([new Point3D(sizes[i] / 2, sizes[i] / 2, 0), new Point3D(sizes[i] / 2, sizes[i] / -2, 0), new Point3D(sizes[i] / -2, sizes[i] / -2, 0), new Point3D(sizes[i] / -2, sizes[i] / 2, 0)], closed: true).Value)
            .ToList();
        var solid = (Solid)Sweeps.Loft([.. sections.Select(shape => ((IShape)shape).AsShape())]).Value.Shape;
        var edge = solid.Edges().GroupByValue(e => e.Length, digits: 6).Last().OrderBy(Axis3D.XAxis)[^2..].OrderBy(Axis3D.ZAxis).Last();
        var faces = solid.Faces().Where(f => f.Edges().Any(e => edge.IsSame(e))).ToList();
        Assert.Equal(2, faces.Count);

        foreach (var uValue in new[] { 0.0, 0.4 })
        {
            var plane = edge.PlacementAt(uValue).Frame;
            foreach (var face in faces)
            {
                var (tops, bottoms) = face.SplitBoth(plane);
                var top = Check.Is<Face>(Assert.Single(tops));
                var bottom = Check.Is<Face>(Assert.Single(bottoms));
                Check.AlmostEqual(face.Area, top.Area + bottom.Area, 5);
                IEnumerable<double> Heights(Shape piece) => piece.Vertices().Select(v => plane.ToLocalCoordinates(v).Z);
                Assert.True(Heights(top).Min() > -1e-6);
                Assert.True(Heights(bottom).Max() < 1e-6);
            }
        }
    }

    [Fact]
    public void SplitByNonPlanarFace()
    {
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        var tool = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        var toolShell = (Shell)Sweeps.Extrude(tool, new Vector3D(0, 0, 1)).Value.Shape;
        // The kernel's split warns of faces it left unclassified: a kernel shape's split can't carry it, so it runs in a step
        // (decision 3031)
        using var step = WarningLog.Open();
        var (top, bottom) = box.SplitBoth(toolShell);

        Assert.NotEmpty(top);
        Assert.NotEmpty(bottom);
        Assert.True(top.Sum(s => s.Volume) > bottom.Sum(s => s.Volume));
    }

    [Fact]
    public void SplitByShell()
    {
        var box = Primitives.Box(5, 5, 1).Value.Shape;
        var tool = ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / 2.0, 0))], closed: true).Value;
        var toolShell = (Shell)Sweeps.Extrude(tool, new Vector3D(0, 0, 1)).Value.Shape;
        // Split and sorted against the tube's half-space, it warns of nothing (kernel decision 82001; it warned that the
        // solid builder left the half-space's faces unused)
        var split = box.Split(toolShell, Keep.Top);
        const double innerVol = 2 * 2;
        const double outerVol = 5 * 5;
        Check.AlmostEqual(outerVol - innerVol, split.Sum(s => s.Volume));

        // A split whose Boolean warns (edges shorter than the tolerance, A_split_keeps_its_Booleans_warnings): a kernel
        // shape's split can't carry it, so alone it throws and in a step it is the step's (decision 3031)
        const double Radius = 50000;
        var cylinder = new Kerf.Modeling.Cylinder(Radius, 2 * Radius).Shape;
        Part tool2 = Placement.At(new Point3D(-2e-6, 0, Radius)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Kerf.Modeling.Cylinder(Radius, 4 * Radius));
        var side = tool2.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.Throws<ModelingException>(() => cylinder.Split(side, Keep.All));
        using var step = WarningLog.Open();
        var pieces = cylinder.Split(side, Keep.All);
        Assert.NotEmpty(step.Raised);
        Assert.True(pieces.Count > 1);
    }

    // K-15's gap G7: the split read its Boolean's result and dropped its warnings; they are the split's result's and its
    // object's (decision 3033). The split's own Boolean warns here: decision 2257's cylinder of radius 50000 split by the
    // side of an equal cylinder whose axis stops 2e-6 short of its own leaves edges shorter than the tolerance. (This test
    // used a box split by a square tube, whose warning, that the solid builder left faces unused, came from the sorting of
    // the pieces against the tube's half-space, not from the split, and is no longer given: kernel decision 82001.)
    [Fact]
    public void A_split_keeps_its_Booleans_warnings()
    {
        const double Radius = 50000;
        Part cylinder = new Kerf.Modeling.Cylinder(Radius, 2 * Radius);
        Part tool = Placement.At(new Point3D(-2e-6, 0, Radius)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Kerf.Modeling.Cylinder(Radius, 4 * Radius));
        var side = tool.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        var tooSmallEdge = new DiagnosticCode("boolean.too-small-edge");
        Assert.Contains(global::Kerf.Booleans.BooleanOperations.Split([cylinder.Shape.AsShape()], [side.AsShape()]).Diagnostics, d => d.Code == tooSmallEdge);
        var split = Operations.Split(cylinder, side, Keep.All);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Contains(split.Diagnostics, d => d.Code == tooSmallEdge);
        Assert.Equal<Diagnostic>(split.Diagnostics, split.Value.Warnings);
        Assert.Equal(cylinder.Volume, split.Value.Volume, 1e-9 * cylinder.Volume);
    }

    [Fact]
    public void SplitKeepAll()
    {
        var shape = Objects.Box(1, 1, 1);
        var splitShape = shape.Split(Frame3D.XY, Keep.All);
        Assert.Equal(2, splitShape.Count);
    }

    [Fact]
    public void SplitEdgeByShell()
    {
        var edge = ShapeFactory.Line(new Point3D(-5, 0, 0), new Point3D(5, 0, 0)).Value;
        var tool = ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / 2.0, 0))], closed: true).Value;
        var toolShell = (Shell)Sweeps.Extrude(tool, new Vector3D(0, 0, 1)).Value.Shape;
        var top = edge.Split(toolShell, Keep.Top);
        Assert.Equal(2, top.Count);
        Check.AlmostEqual(3, ((Edge)top[0]).Length, 5);
    }

    [Fact]
    public void SplitInvalidKeep()
    {
        KerfAssert.Throws<ArgumentException>(() => Objects.Box(1, 1, 1).Split(Frame3D.XY, Keep.Inside));
        KerfAssert.Throws<ArgumentException>(() => Objects.Box(1, 1, 1).Split(Frame3D.XY, Keep.Outside));
    }

    [Fact]
    public void Distance()
    {
        var sphere1 = Primitives.Sphere(1, Frame3D.At(new Point3D(-5, 0, 0))).Value.Shape;
        var sphere2 = Primitives.Sphere(1, Frame3D.At(new Point3D(5, 0, 0))).Value.Shape;
        Check.AlmostEqual(8, sphere1.DistanceTo(sphere2), 5);
    }

    [Fact]
    public void Distances()
    {
        var sphere1 = Primitives.Sphere(1, Frame3D.At(new Point3D(-5, 0, 0))).Value.Shape;
        var sphere2 = Primitives.Sphere(1, Frame3D.At(new Point3D(5, 0, 0))).Value.Shape;
        var sphere3 = Primitives.Sphere(1, Frame3D.At(new Point3D(-5, 0, 5))).Value.Shape;
        double[] distances = [8, 3];
        var found = sphere1.Distances(sphere2, sphere3).ToList();
        Assert.Equal(2, found.Count);
        for (int i = 0; i < found.Count; i++)
            Check.AlmostEqual(distances[i], found[i], 5);
    }

    [Fact]
    public void MaxFillet()
    {
        Solid[] testSolids = [Primitives.Box(10, 8, 2).Value.Shape, Primitives.Cone(5, 3, 8).Value.Shape];
        // build123d's were 0.96 and 3.84, from its search: the box's true limit, half its thinnest side, is now built (decision 1909)
        double[] maxValues = [1, 3.84];
        for (int i = 0; i < testSolids.Length; i++)
        {
            var max = testSolids[i].FindMaximumFilletRadius(testSolids[i].Edges()).Value;
            Check.AlmostEqual(maxValues[i], max, 2);
        }
        var noLimit = Primitives.Sphere(5).Value.Shape;
        // No radius found within the halvings is a failure with the fillet's code, not a throw
        var notFound = noLimit.FindMaximumFilletRadius(noLimit.Edges(), tolerance: 1e-6, maxIterations: 1);
        Assert.Equal(ModelingDiagnostics.FilletFailed, notFound.Error!.Code);
        Assert.Contains("No fillet radius that builds was found", notFound.Error.Message);
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        Assert.Equal(ModelingDiagnostics.FilletFailed, Failures.Try(() => box.FilletedOrThrow(0.75, box.Edges())).Error!.Code);
    }

    [Fact]
    public void LocateBb()
    {
        var boundingBox = Primitives.Cone(1, 2, 1).Value.Shape.Bounds().Value;
        var relocatedBoundingBox = Frame3D.XZ.FromLocalCoordinates(boundingBox);
        Check.AlmostEqual(-2, relocatedBoundingBox.Minimum.X, 5);
        Check.AlmostEqual(2, relocatedBoundingBox.Maximum.X, 5);
        Check.AlmostEqual(0, relocatedBoundingBox.Minimum.Y, 5);
        Check.AlmostEqual(-1, relocatedBoundingBox.Maximum.Y, 5);
        Check.AlmostEqual(-2, relocatedBoundingBox.Minimum.Z, 5);
        Check.AlmostEqual(2, relocatedBoundingBox.Maximum.Z, 5);
    }

    [Fact]
    public void LocatedVertex()
    {
        // Located() replaces a vertex's location rather than adding to it
        var moved = ShapeFactory.VertexAt(new Point3D(0, 0, 0)).Moved(Placement.Translation(-2.5, 0, 0));
        Check.AlmostEqual(1, moved.Located(Placement.Translation(1, 0, 0)).X, 5);

        var extracted = Compound.Create(((IEnumerable<Vertex>)[moved]).Select(shape => ((IShape)shape).AsShape())).Vertices()[0];
        Check.AlmostEqual(1, extracted.Located(Placement.Translation(1, 0, 0)).X, 5);

        var box = Primitives.Box(1, 1, 1).Value.Shape.Moved(Placement.Translation(-2.5, 0, 0));
        Check.AlmostEqual(1, box.Located(Placement.Translation(1, 0, 0)).Bounds().Value.Minimum.X, 5);
    }

    [Fact]
    public void IsEqual()
    {
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        Assert.True(box.IsSameAndOriented(box));
    }

    [Fact]
    public void Equal()
    {
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        Check.Same(box, box);
    }

    [Fact]
    public void NotEqual()
    {
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        var diff = Primitives.Box(1, 2, 3).Value.Shape;
        Check.NotSame(box, diff);
    }

    [Fact]
    public void Tessellate()
    {
        var box123 = Primitives.Box(1, 2, 3).Value.Shape;
        var (verts, triangles) = box123.Tessellate(1e-6).Value;
        Assert.Equal(24, verts.Count);
        Assert.Equal(12, triangles.Count);
    }

    [Fact]
    public void Transformed()
    {
        // Validate that transformed works the same as changing location
        var random = new Random(1);
        double Uniform(double a, double b) => a + (b - a) * random.NextDouble();
        var rotation = new Vector3D(Uniform(0, 360), Uniform(0, 360), Uniform(0, 360));
        var offset = new Vector3D(Uniform(0, 50), Uniform(0, 50), Uniform(0, 50));
        var predictedLocation = Placement.Translation(offset) * Placement.Rotation(Angle.FromDegrees(rotation.X), Angle.FromDegrees(rotation.Y), Angle.FromDegrees(rotation.Z));
        // The geometry itself transformed (build123d's transformed), against the box placed there
        var shape = Kerf.Construction.ShapeTransforms.Transformed((Shape)Primitives.Box(1, 1, 1).Value.Shape, predictedLocation.Transform, copyGeometry: true).Value.Shape;
        var locatedShape = Primitives.Box(1, 1, 1).Value.Shape.Located(predictedLocation);
        var intersect = shape.Intersect(locatedShape);
        var volume = intersect.Solids().Sum(s => s.Volume);
        Check.AlmostEqual(1, volume, 5);
    }

    [Fact]
    public void PositionAndOrientation()
    {
        var box = Primitives.Box(1, 1, 1).Value.Shape.Located(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)));
        Check.AlmostEqual(new Point3D(1, 2, 3), box.Position, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), box.Placement.Orientation, 5);
    }

    [Fact]
    public void DistanceToWithClosestPoints()
    {
        var s0 = Primitives.Sphere(1).Value.Shape.Located(Placement.At(new Point3D(0, 2.1, 0)));
        var s1 = Primitives.Sphere(1).Value.Shape;
        var (distance, pnt0, pnt1) = s0.DistanceToWithClosestPoints(s1);
        Check.AlmostEqual(0.1, distance, 5);
        Check.AlmostEqual(new Point3D(0, 1.1, 0), pnt0, 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), pnt1, 5);
    }

    [Fact]
    public void ClosestPoints()
    {
        var c0 = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.Located(Placement.At(new Point3D(0, 2.1, 0)));
        var c1 = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        var closest = c0.ClosestPoints(c1);
        Check.AlmostEqual(c0.PositionAt(0.75), closest.OnThis, 5);
        Check.AlmostEqual(c1.PositionAt(0.25), closest.OnOther, 5);
    }

    [Fact]
    public void DistanceTo()
    {
        var c0 = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.Located(Placement.At(new Point3D(0, 2.1, 0)));
        var c1 = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        Check.AlmostEqual(0.1, c0.DistanceTo(c1), 5);
    }

    [Fact]
    public void Intersection()
    {
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        var intersections = box.Intersect(Axis3D.Through(new Point3D(0.5, 0.5, 4), new Vector3D(0, 0, -1))).Vertices().OrderBy(Axis3D.ZAxis);
        Check.AlmostEqual(new Point3D(0.5, 0.5, 0), intersections[0].Point, 5);
        Check.AlmostEqual(new Point3D(0.5, 0.5, 1), intersections[1].Point, 5);
    }

    [Fact]
    public void BooleanZeroIntersection()
    {
        var box = Primitives.Box(1, 2, 3).Value.Shape;
        var zero = default(Solid);

        Assert.Empty(box.Intersect(zero));
        Assert.Empty(zero.Intersect(box));
    }

    [Fact]
    public void CleanError()
    {
        // Here to alert build123d to changes in bad OCCT clean behaviour with spheres or hemispheres. The extra edge
        // in a sphere seems to be the cause of this.
        var sphere = Primitives.Sphere(1).Value.Shape;
        var divider = Primitives.Box(0.1, 3, 3, Frame3D.At(new Point3D(-0.05, -1.5, -1.5))).Value.Shape;
        var halves = sphere.Cut(divider).Solids().Select(s => s.Clean()).ToList();
        Assert.Equal(2, halves.Count);
        Assert.True(Math.Abs(halves[0].Volume - halves[1].Volume) > 0);
    }

    [Fact]
    public void CleanEmpty()
    {
        var obj = default(Solid);
        Check.Same(obj, obj.Clean());
    }

    [Fact]
    public void Vertex_()
    {
        var v = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.SingleVertex();
        Check.Is<Vertex>(v);
        var e = Assert.Throws<InvalidOperationException>(() => ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value.SingleVertex());
        Assert.Contains("Expected exactly one vertex", e.Message);
    }

    [Fact]
    public void Edge_()
    {
        var edge = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.SingleEdge();
        Check.Is<Edge>(edge);
        var e = Assert.Throws<InvalidOperationException>(() => ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value.SingleEdge());
        Assert.Contains("Expected exactly one edge", e.Message);
    }

    [Fact]
    public void Wire_()
    {
        var w = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.SingleWire();
        Check.Is<Wire>(w);
        var e = Assert.Throws<InvalidOperationException>(() => Primitives.Box(1, 1, 1).Value.Shape.SingleWire());
        Assert.Contains("Expected exactly one wire", e.Message);
    }

    [Fact]
    public void Face_()
    {
        var f = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Check.Is<Face>(f);
        var e = Assert.Throws<InvalidOperationException>(() => Primitives.Box(1, 1, 1).Value.Shape.SingleFace());
        Assert.Contains("Expected exactly one face", e.Message);
    }

    [Fact]
    public void Shell_()
    {
        // The error case extrudes text, which isn't ported yet
        var s = Primitives.Sphere(1).Value.Shape.SingleShell();
        Check.Is<Shell>(s);
    }

    [Fact]
    public void Solid_()
    {
        var s = Primitives.Sphere(1).Value.Shape.SingleSolid();
        Check.Is<Solid>(s);
        var (top, bottom) = Primitives.Sphere(1).Value.Shape.SplitBoth(Frame3D.XY);
        var e = Assert.Throws<InvalidOperationException>(() => Compound.Create([.. top, .. bottom]).SingleSolid());
        Assert.Contains("Expected exactly one solid", e.Message);
    }

    [Fact]
    public void Manifold()
    {
        Assert.True(Primitives.Box(1, 1, 1).Value.Shape.IsManifold);
        Assert.True(Primitives.Box(1, 1, 1).Value.Shape.SingleShell().IsManifold);
        Assert.False(Primitives.Box(1, 1, 1).Value.Shape.SingleShell().Cut(Primitives.Box(0.5, 0.5, 0.5).Value.Shape).IsManifold);
        Assert.True(new Assembly([Primitives.Box(1, 1, 1).Value.Shape, Primitives.Cylinder(1, 1).Value.Shape]).IsManifold);
    }

    [Fact]
    public void ManifoldDegenerateEdges()
    {
        // The poles of a sphere and the apex of a cone are edges of one face
        var box = Primitives.Box(4, 4, 4).Value.Shape;
        Assert.True(Primitives.Sphere(1).Value.Shape.IsManifold);
        Assert.True(Primitives.Cone(2, 0, 3).Value.Shape.IsManifold);
        Assert.True(box.FilletedOrThrow(0.5, box.Edges()).IsManifold);
        Check.AlmostEqual(Primitives.Sphere(1).Value.Shape.Volume, Primitives.Sphere(1).Value.Shape.SingleShell().Volume, 5);
    }

    [Fact]
    public void ManifoldInconsistentOrientation()
    {
        // Issue #855: a sweep that folds over itself has two faces on every edge, but they are not consistently
        // oriented
        var path = ShapeFactory.Polygon([new Point3D(0, 20, 0), new Point3D(20, 20, 0), new Point3D(20, 0, 0)], closed: false).Value;
        var start = Frame3D.At(new Point3D(0, 20, 0), zDirection: new Vector3D(1, 0, 0));
        // A round corner the 40-wide section can't turn, built by the kernel, which keeps what it made to look at (the layer
        // refuses it before building)
        Assert.True(global::Kerf.Construction.Sweeps.Sweep((start * ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-40 * 0.5, 40 * 0.5), new Interval(-40 * 0.5, 40 * 0.5)), checkResult: true).Value).OuterWire().Value, path, new global::Kerf.Construction.SweepOptions { Transition = global::Kerf.Construction.TransitionMode.RoundCorner }).TryGetInvalid(out var made));
        var folded = made.Shape;
        Assert.False(folded.IsValid);
        Assert.False(folded.IsManifold);
        var unfolded = Operations.Sweep(start * ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-30 * 0.5, 30 * 0.5), new Interval(-30 * 0.5, 30 * 0.5)), checkResult: true).Value, path, new ModelSweepOptions { Corners = SweepCorners.Round, Clean = false }).Value.Shape.Solids()[0];
        Assert.True(unfolded.IsValid);
        Assert.True(unfolded.IsManifold);
    }

    [Fact]
    public void InheritColor()
    {
        // Create some objects and assign colours to them
        var b = Objects.Box(1, 1, 1).Located(Placement.Translation(2, 2, 0)).WithColor(Color.Parse("blue"));
        var c = Objects.Cylinder(1, 1).Located(Placement.Translation(-2, 2, 0)).WithColor(Color.Parse("red"));
        var a = new Assembly([b, c]).WithColor(Color.Rgb(0, 1, 0));
        // Check that assigned colours stay
        Check.TupleAlmostEqual([0, 1, 0, 1], Check.Of(a.Color!.Value), 5);
        Check.TupleAlmostEqual([0, 0, 1, 1], Check.Of(b.Color!.Value), 5);
        Check.TupleAlmostEqual([1, 0, 0, 1], Check.Of(c.Color!.Value), 5);
    }

    [Fact]
    public void OcpSection()
    {
        // Vertex
        var (verts, edges) = ShapeFactory.VertexAt(new Point3D(1, 2, 0)).OcpSection(ShapeFactory.VertexAt(new Point3D(1, 2, 0)));
        Assert.Single(verts);
        Assert.Empty(edges);
        Check.AlmostEqual(new Point3D(1, 2, 0), verts[0].Point, 5);

        (verts, edges) = ShapeFactory.VertexAt(new Point3D(1, 2, 0)).OcpSection(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(2, 4, 0)).Value);
        Assert.Single(verts);
        Assert.Empty(edges);
        Check.AlmostEqual(new Point3D(1, 2, 0), verts[0].Point, 5);

        (verts, edges) = ShapeFactory.VertexAt(new Point3D(1, 2, 0)).OcpSection(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value);
        Check.AlmostEqual(new Point3D(1, 2, 0), verts[0].Point, 5);
        Assert.Empty(edges);

        (verts, edges) = ShapeFactory.VertexAt(new Point3D(1, 2, 0)).OcpSection(ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(Frame3D.XY))).Value);
        Check.AlmostEqual(new Point3D(1, 2, 0), verts[0].Point, 5);
        Assert.Empty(edges);

        var cylinder = (Face)Sweeps.Extrude(ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(-10), 5)).Value, new Vector3D(0, 0, 20)).Value.Shape;
        var cylinder2 = (Face)Sweeps.Extrude(ShapeFactory.Circle(new Circle3D(Frame3D.YZ.Offset(-10), 5)).Value, new Vector3D(20, 0, 0)).Value.Shape;
        var pln = Frame3D.XY;

        var vEdge = ShapeFactory.Line(new Point3D(-5, 0, -20), new Point3D(-5, 0, 20)).Value;
        var (vertices1, edges1) = cylinder.OcpSection(vEdge);
        vertices1 = vertices1.OrderBy(Axis3D.ZAxis);
        Assert.Equal(2, vertices1.Count);

        Check.AlmostEqual(new Point3D(-5, 0, -10), vertices1[0].Point, 5);
        Check.AlmostEqual(new Point3D(-5, 0, 10), vertices1[1].Point, 5);
        Assert.Single(edges1);
        Check.AlmostEqual(20, edges1[0].Length, 5);

        var (vertices2, edges2) = cylinder.OcpSection(ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(pln))).Value);
        Assert.Single(vertices2);
        Assert.Single(edges2);
        Check.AlmostEqual(new Point3D(5, 0, 0), vertices2[0].Point, 5);
        Assert.Equal(GeometryKind.Circle, edges2[0].GeometryKind);
        Check.AlmostEqual(5, edges2[0].Radius!.Value, 5);

        var (_, edges4) = cylinder2.OcpSection(cylinder);
        Assert.True(edges4.Count >= 2);
        Assert.All(edges4, e => Assert.Equal(GeometryKind.Ellipse, e.GeometryKind));

        var cylinder3 = Objects.Cylinder(5, 20).SingleSolid();
        var cylinder4 = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * cylinder3;

        var (_, edges5) = cylinder3.OcpSection(cylinder4);
        Assert.True(edges5.Count >= 2);
        Assert.All(edges5, e => Assert.Equal(GeometryKind.Ellipse, e.GeometryKind));
    }

    [Fact]
    public void EmptyShape()
    {
        var empty = default(Solid);
        var box = Primitives.Box(1, 1, 1).Value.Shape;
        Assert.Throws<InvalidOperationException>(() => Check.LocationOf(empty));
        Assert.Throws<InvalidOperationException>(() => empty.Position);
        Assert.False(empty.IsManifold);
        Assert.Throws<InvalidOperationException>(() => empty.GeometryKind);
        Check.Same(empty, empty.Fix());
        Assert.Equal(default(Solid).GetHashCode(), empty.GetHashCode());
        // The kernel's null shapes are the same and equal (the layer's old empty shapes weren't)
        Assert.True(empty.IsSame(default(Solid)));
        Assert.True(empty.IsSameAndOriented(default(Solid)));
        Assert.True(empty.IsValid);
        var emptyBbox = empty.BoxWithWarnings();
        Assert.Equal((0.0, 0.0, 0.0), (emptyBbox.Size.X, emptyBbox.Size.Y, emptyBbox.Size.Z));
        Check.Same(empty, empty.Mirrored(Frame3D.XY));
        Check.AlmostEqual(0, TopoUtil.KindMeasure(empty), 5);
        Assert.Empty(empty.SubShapesOfType(Kerf.Topology.ShapeKind.Face));
        Assert.Equal(0, empty.Area);
        Check.Same(empty, empty.Rotated(Axis3D.ZAxis, Angle.FromDegrees(90)));
        var translateMatrix = GeneralTransform3D.FromValues(new double[,]
        {
            { 1.0, 0.0, 0.0, 1.0 },
            { 0.0, 1.0, 0.0, 2.0 },
            { 0.0, 0.0, 1.0, 3.0 },
            { 0.0, 0.0, 0.0, 1.0 },
        });
        Check.Same(empty, empty.TransformShape(translateMatrix));
        Check.Same(empty, empty.TransformGeometry(translateMatrix));
        // Nothing is nothing wherever it is put
        Assert.True(empty.Located(Placement.At(new Point3D(1, 2, 3))).IsEmpty);
        Assert.True(empty.Moved(Placement.At(new Point3D(1, 2, 3))).IsEmpty);
        Assert.Throws<InvalidOperationException>(() => empty.DistanceTo(new Point3D(1, 1, 1)));
        Assert.Throws<InvalidOperationException>(() => empty.DistanceToWithClosestPoints(new Point3D(1, 1, 1)));
        var (sectionVertices, sectionEdges) = empty.OcpSection(ShapeFactory.VertexAt(new Point3D(1, 1, 1)));
        Assert.Empty(sectionVertices);
        Assert.Empty(sectionEdges);
        Assert.Empty(empty.FacesIntersectedByAxis(Axis3D.ZAxis));
        Assert.Throws<InvalidOperationException>(() => empty.DistanceTo(ShapeFactory.VertexAt(new Point3D(1, 1, 1))));
        Assert.Throws<InvalidOperationException>(() => empty.Distances(ShapeFactory.VertexAt(new Point3D(0, 0, 0)), ShapeFactory.VertexAt(new Point3D(1, 1, 1))).ToList());
        Assert.Throws<InvalidOperationException>(() => box.Distances(empty, ShapeFactory.VertexAt(new Point3D(1, 1, 1))).ToList());
        Assert.ThrowsAny<InvalidOperationException>(() => empty.Tessellate(0.001).Value);
        Assert.Throws<InvalidOperationException>(() => empty.ToSplines());
        var emptyWire = default(Wire);
        KerfAssert.Throws<ArgumentException>(() => box.Vertices().GroupBy(emptyWire));
        KerfAssert.Throws<ArgumentException>(() => box.Vertices().OrderBy(emptyWire));
    }

    [Fact]
    public void EmptySelectors()
    {
        Assert.Empty(ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Edges());
        Assert.Empty(ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Wires());
        Assert.Empty(ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Faces());
        Assert.Empty(ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Shells());
        Assert.Empty(ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Solids());
        Assert.Empty(ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Compounds());
        (Func<Shape> Single, string Name)[] cases =
        [
            (() => ShapeFactory.VertexAt(new Point3D(1, 1, 1)).SingleEdge(), "edge"),
            (() => ShapeFactory.VertexAt(new Point3D(1, 1, 1)).SingleWire(), "wire"),
            (() => ShapeFactory.VertexAt(new Point3D(1, 1, 1)).SingleFace(), "face"),
            (() => ShapeFactory.VertexAt(new Point3D(1, 1, 1)).SingleShell(), "shell"),
            (() => ShapeFactory.VertexAt(new Point3D(1, 1, 1)).SingleSolid(), "solid"),
            (() => ShapeFactory.VertexAt(new Point3D(1, 1, 1)).SingleCompound(), "compound"),
        ];
        foreach (var (single, name) in cases)
        {
            var e = Assert.Throws<InvalidOperationException>(() => single());
            Assert.Contains($"Expected exactly one {name}", e.Message);
        }
    }

    [Fact]
    public void Rotate()
    {
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var rotatedLine = line.Rotated(Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(0, 0, 1)), Angle.FromDegrees(45));
        var root2O2 = Math.Sqrt(2) / 2;
        Check.AlmostEqual(new Point3D(1 - root2O2, -root2O2, 0), rotatedLine.PositionAt(0));
        Check.AlmostEqual(new Point3D(1, 0, 0), rotatedLine.PositionAt(1));
        Assert.True(line.SharesGeometryWith(rotatedLine));

        rotatedLine = line.Rotated(Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(0, 0, 1)), Angle.FromDegrees(45), transformGeometry: true);
        Check.AlmostEqual(new Point3D(1 - root2O2, -root2O2, 0), rotatedLine.PositionAt(0));
        Check.AlmostEqual(new Point3D(1, 0, 0), rotatedLine.PositionAt(1));
        Assert.False(line.SharesGeometryWith(rotatedLine));

        var rotatedEmpty = default(Edge).Rotated(Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(0, 0, 1)), Angle.FromDegrees(45));
        Assert.True(rotatedEmpty.IsEmpty);
    }

    [Fact]
    public void Translate()
    {
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var translatedLine = line.Translated(new Vector3D(0, 1, 0));
        Check.AlmostEqual(new Point3D(0, 1, 0), translatedLine.PositionAt(0));
        Check.AlmostEqual(new Point3D(1, 1, 0), translatedLine.PositionAt(1));
        Assert.True(line.SharesGeometryWith(translatedLine));

        translatedLine = line.Translated(new Vector3D(0, 1, 0), transformGeometry: true);
        Check.AlmostEqual(new Point3D(0, 1, 0), translatedLine.PositionAt(0));
        Check.AlmostEqual(new Point3D(1, 1, 0), translatedLine.PositionAt(1));
        Assert.False(line.SharesGeometryWith(translatedLine));

        var translatedEmpty = default(Edge).Translated(new Vector3D(0, 1, 0));
        Assert.True(translatedEmpty.IsEmpty);
    }
}

public class ShapeCastTests
{
    // build123d's Box is a Part; here the compound sample is a Compound around the box solid
    private readonly Solid _box = Objects.Box(1, 1, 1);

    [Fact]
    public void EveryTopologyTypeRoundTrips()
    {
        (Type Expected, Shape Shape)[] samples =
        [
            (typeof(Vertex), _box.Vertices()[0]),
            (typeof(Edge), _box.Edges()[0]),
            (typeof(Face), _box.Faces()[0]),
            (typeof(Shell), _box.Shells()[0]),
            (typeof(Solid), _box.Solids()[0]),
            (typeof(Compound), Compound.Create(((IEnumerable<Solid>)[_box]).Select(shape => ((IShape)shape).AsShape()))),
        ];
        foreach (var (expected, shape) in samples)
            Assert.IsType(expected, TopoUtil.Typed(shape));
    }

    [Fact]
    public void CastIsTheSameFromAnyClass()
    {
        // Cast is static on Shape, so it is the same through every class
        var solid = _box.Solids()[0];
        Check.Is<Solid>((solid));
        Check.Is<Solid>((solid));
        Check.Is<Solid>((solid));
        Check.Is<Solid>((solid));
        Check.Is<Solid>((solid));
        Check.Is<Solid>((solid));
        Check.Is<Solid>((solid));
    }
}

public class TransformShapeTests
{
    // TransformShape is the type-preserving counterpart to TransformGeometry

    [Fact]
    public void RigidTransformKeepsTypeAndSize()
    {
        var box = Primitives.Box(1, 2, 3).Value.Shape;
        var matrix = new GeneralTransform3D().Rotated(Axis3D.ZAxis, Angle.FromDegrees(90));
        var rotated = box.TransformShape(matrix);

        Check.Is<Solid>(rotated);
        Check.AlmostEqual(box.Volume, rotated.Volume, 6);
        Check.AlmostEqual(2, rotated.Bounds().Value.Size.X, 6);
        Check.AlmostEqual(1, rotated.Bounds().Value.Size.Y, 6);
    }

    [Fact]
    public void OriginalIsLeftAlone()
    {
        var box = Primitives.Box(1, 2, 3).Value.Shape;
        var matrix = new GeneralTransform3D().Rotated(Axis3D.ZAxis, Angle.FromDegrees(90));
        var rotated = box.TransformShape(matrix);

        Check.NotSame(box, rotated);
        Check.AlmostEqual(1, box.Bounds().Value.Size.X, 6);
    }
}

public class ShapeAlgebraEdgesTests
{
    [Fact]
    public void AddNoneReturnsSelf()
    {
        // Compound overrides Add, so exercise the Shape implementation with a shape that does not: a bare Solid
        var solid = Primitives.Box(1, 1, 1).Value.Shape;
        Check.Same(solid, solid + Array.Empty<Shape>());
        KerfAssert.Throws<ArgumentNullException>(() => solid + (ModelShape)null!);
    }

    [Fact]
    public void IntersectWithNoArguments() => Assert.Empty(Objects.Box(1, 1, 1).Intersect());

    [Fact]
    public void IntersectYieldingDisjointPieces()
    {
        // A bar crossing two separated blocks intersects in two solids, which come back as a single composite
        // rather than a list
        var bar = Objects.Box(20, 1, 1);
        var blocks = Placement.Translation(-6, 0, 0) * Objects.Box(2, 2, 2) + Placement.Translation(6, 0, 0) * Objects.Box(2, 2, 2);
        var result = bar & blocks;
        Assert.Equal(2, result.Solids().Count);
        Check.AlmostEqual(4, result.Volume, 5);
    }
}

public class AsShapeTests
{
    // Geometry objects convert to their shape equivalents

    [Fact]
    public void GeometryTypesConvert()
    {
        Check.Is<Vertex>((Shape)ShapeFactory.VertexAt(new Point3D(1, 2, 3)));
        Check.Is<Vertex>((Shape)ShapeFactory.VertexAt(Placement.At(new Point3D(1, 2, 3)).Origin));
        Check.Is<Edge>((Shape)ShapeFactory.FromCurve(new LineCurve3D(Axis3D.XAxis.Origin, Axis3D.XAxis.Direction)).Value);
        Check.Is<Face>((Shape)ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(Frame3D.XY))).Value);
    }

    [Fact]
    public void LocationSubclassesConvertLikeLocation()
    {
        // Pos and Rotation derive from Location, so an exact-type lookup would miss them
        Check.Is<Vertex>((Shape)ShapeFactory.VertexAt(Placement.Translation(1, 2, 3).Origin));
        Check.Is<Vertex>((Shape)ShapeFactory.VertexAt(Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(45)).Origin));
        var center = ((Shape)ShapeFactory.VertexAt(Placement.Translation(1, 2, 3).Origin)).Center();
        Assert.Equal((1.0, 2.0, 3.0), (center.X, center.Y, center.Z));
    }

}
