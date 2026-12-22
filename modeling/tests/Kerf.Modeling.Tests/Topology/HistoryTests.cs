// Ported from build123d tests/test_direct_api/test_history.py.
// Omitted or changed:
// - ModelHistory.relocation_history: the final check reads the private OCCT history (HasModified); here every face
//   of the record of an unmoved shape maps to nothing instead.
// - ModelHistory.recorded_placements_preserve_last_and_new_geometry: the BuildPart/insert comparison and the
//   cold-cache check (which clears the private _traces) are left out.
// - ModelHistory.deep_copy_drops_the_record: copy.deepcopy has no counterpart.
// - ModelHistory.merge_returns_self_and_tolerates_none: records are immutable, so merging an empty record returns a
//   new record rather than self; only the None case returns the same record.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ShapeHistoryTests
{
    readonly Solid _box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
    readonly Face _top;

    public ShapeHistoryTests() => _top = _box.Faces().OrderBy(Axis3D.ZAxis)[^1];

    /// <summary>
    /// A cylinder standing on the box: the top is rebuilt around the cylinder's own bottom circle, the cylinder's
    /// bottom cap is removed, everything else is left alone and nothing is generated.
    /// </summary>
    [Fact]
    public void BooleanRecordsUntouchedModifiedRemovedAndGenerated()
    {
        using var log = HistoryLog.Open();
        var cylinder = global::Kerf.Construction.Primitives.Cylinder(2, 5, Frame3D.At(new Point3D(5, 5, 10))).Value.Shape;
        var fused = _box.Fuse(cylinder);
        var history = fused.History;
        Assert.IsType<ModelHistory>(history);
        Assert.Single(history.Modified(_top));
        foreach (var side in _box.Faces().NotParallelTo(Axis3D.ZAxis))
        {
            Assert.Empty(history.Modified(side));
            Assert.False(history.IsRemoved(side));
        }
        var bottomCap = cylinder.Faces().OrderBy(Axis3D.ZAxis)[0];
        Assert.True(history.IsRemoved(bottomCap));
        Assert.Empty(history.Generated(_top));

        // A cylinder through the box: the circles where it pierces the top and bottom are generated from those faces
        var through = _box.Fuse(global::Kerf.Construction.Primitives.Cylinder(2, 20, Frame3D.At(new Point3D(5, 5, -5))).Value.Shape);
        history = through.History!;
        Assert.NotEmpty(history.Generated(_top));
        Assert.Single(history.Modified(_top));
    }

    /// <summary>After a fuse and a clean the original face still maps to one face.</summary>
    [Fact]
    public void CleanHistoryIsMergedIntoTheBoolean()
    {
        using var log = HistoryLog.Open();
        var slab = global::Kerf.Construction.Primitives.Box(10, 10, 5, Frame3D.At(new Point3D(0, 0, 10))).Value.Shape;
        var fused = _box.Fuse(slab);   // coplanar sides are unified by the clean
        var history = fused.History!;
        var side = _box.Faces().OrderBy(Axis3D.XAxis)[0];
        var merged = history.Modified(side);
        Assert.Single(merged);
        Check.AlmostEqual(150, ((Face)(merged[0])).Area, 5);
    }

    [Fact]
    public void TraceAnswersFromTheResultSide()
    {
        using var log = HistoryLog.Open();
        var cylinder = global::Kerf.Construction.Primitives.Cylinder(2, 20, Frame3D.At(new Point3D(5, 5, -5))).Value.Shape;
        var fused = _box.Fuse(cylinder);
        var trace = fused.History!.TraceOf([_box]);
        int untouched = 0, modified = 0, generated = 0, other = 0;
        foreach (var face in fused.Faces())
        {
            if (trace.IsUntouched(face))
                untouched++;
            else if (trace.IsModified(face))
                modified++;
            else if (trace.IsGenerated(face))
                generated++;
            else
                other++;
        }
        // four box sides untouched, top and bottom rebuilt, and the cylinder's faces are not the box's at all
        Assert.Equal((4, 2, 0, 4), (untouched, modified, generated, other));
        var circles = fused.Edges().Where(e => trace.IsGenerated(e)).ToList();
        Assert.True(circles.Count >= 2);
        Assert.All(circles, e => Assert.Equal(GeometryKind.Circle, e.GeometryKind));
    }

    [Fact]
    public void AlgorithmHistoryFromAFillet()
    {
        using var log = HistoryLog.Open();
        var rounded = _box.FilletedOrThrow(1, _box.Edges().ParallelTo(Axis3D.ZAxis));
        var trace = rounded.History!.TraceOf([_box]);
        var faces = rounded.Faces();
        Assert.Equal(6, faces.Count(f => trace.IsModified(f)));
        Assert.Equal(4, faces.Count(f => trace.IsGenerated(f)));
        Assert.Equal(10, faces.Count(f => trace.IsDescendant(f)));
        // the filleted edges are gone and the fillet faces came from them
        foreach (var edge in _box.Edges().ParallelTo(Axis3D.ZAxis))
        {
            Assert.True(rounded.History!.IsRemoved(edge));
            Assert.Single(rounded.History!.Generated(edge));
        }
    }

    /// <summary>An extrusion generates faces from edges and edges from vertices.</summary>
    [Fact]
    public void AlgorithmHistoryFromAPrism()
    {
        using var log = HistoryLog.Open();
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var vec = new Vector3D(0, 0, 5);
        var prism = global::Kerf.Construction.Sweeps.Extrude(square, vec).Value;
        var history = ModelHistory.FromAlgorithm(s => prism.History.Modified(s), s => prism.History.Generated(s), [square], prism.Shape);
        // The kernel's extrusion history also generates each sub-shape's copy in the top cap (decision 1558)
        foreach (var edge in square.Edges())
            Assert.Single(history.Generated(edge), g => g.Type == ShapeKind.Face);
        foreach (var vertex in square.Vertices())
            Assert.Single(history.Generated(vertex), g => g.Type == ShapeKind.Edge);
        Assert.False(history.IsRemoved(square));
    }

    /// <summary>Sewing rebuilds both faces and merges the shared edge.</summary>
    [Fact]
    public void SewingHistory()
    {
        using var log = HistoryLog.Open();
        var left = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var right = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(4, 0, 0))))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var sewn = global::Kerf.Healing.HealingOperations.Sew([left, right], new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value;
        var history = ModelHistory.FromHistory(sewn.History, [left, right]);
        foreach (var face in new[] { left, right })
            Assert.Single(history.Modified(face));
        // the two coincident edges were merged into one edge of the shell
        var leftEdge = left.Edges().OrderBy(Axis3D.XAxis)[^1];
        var rightEdge = right.Edges().OrderBy(Axis3D.XAxis)[0];
        var mergedLeft = history.Modified(leftEdge);
        var mergedRight = history.Modified(rightEdge);
        Assert.Single(mergedLeft);
        Assert.True(mergedLeft[0].IsSame(mergedRight[0]));
    }

    [Fact]
    public void RelocationHistory()
    {
        using var log = HistoryLog.Open();
        var moved = _box.Moved(Placement.FromFrame(Frame3D.At(new Point3D(1, 2, 3))));
        var history = ModelHistory.FromRelocation(_box, moved);
        foreach (var face in _box.Faces())
        {
            var placed = history.Modified(face);
            Assert.Single(placed);
            Assert.True(placed[0].SharesGeometryWith(face));
            Assert.False(placed[0].IsSame(face));
        }
        // nothing moved, nothing recorded
        var unmoved = ModelHistory.FromRelocation(_box, _box);
        foreach (var sub in ModelHistory.TrackedSubshapes([_box]))
            Assert.Empty(unmoved.Modified(sub));
    }

    [Fact]
    public void RelocationHistoryPreservesRelativeLocations()
    {
        using var log = HistoryLog.Open();
        var initial = Placement.Translation(3, -5, 7) * Placement.Rotation(Angle.FromDegrees(11), Angle.FromDegrees(23), Angle.FromDegrees(37));
        Placement[] motions = [Placement.Translation(13, -7, 5), Placement.Rotation(Angle.FromDegrees(17), Angle.FromDegrees(31), Angle.FromDegrees(-23)), Placement.Translation(-4, 8, 2) * Placement.Rotation(Angle.FromDegrees(-29), Angle.FromDegrees(7), Angle.FromDegrees(41))];
        Solid[] startingShapes = [_box, _box, _box.Moved(initial)];

        foreach (var (before, motion) in startingShapes.Zip(motions))
        {
            var after = before.Moved(motion);
            var history = ModelHistory.FromRelocation(before, after);
            foreach (var subshape in ModelHistory.TrackedSubshapes([before]))
            {
                var mapped = history.Modified(subshape);
                Assert.Single(mapped);
                Assert.True(mapped[0].IsSame(subshape.Moved(motion)));
            }
        }

        var movedOccurrences = _box.Moved(Placement.Translation(20, 0, 0)) + _box.Moved(Placement.Translation(-20, 0, 0));
        Assert.IsType<ModelHistory>(movedOccurrences.History);
        var motion2 = Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(19), Angle.FromDegrees(13), Angle.FromDegrees(-7));
        var relocated = movedOccurrences.Moved(motion2);
        var history2 = ModelHistory.FromRelocation(movedOccurrences, relocated);
        foreach (var subshape in ModelHistory.TrackedSubshapes([movedOccurrences]))
        {
            var mapped = history2.Modified(subshape);
            Assert.Single(mapped);
            Assert.True(mapped[0].IsSame(subshape.Moved(motion2)));
        }
    }

    static double R5(double value) => Math.Round(value, 5) + 0.0;   // + 0.0 turns -0 into 0, as Python's tuples compare

    static string SelectionSignature(Shape shape)
    {
        var c = shape.Center();
        var center = $"({R5(c.X)}, {R5(c.Y)}, {R5(c.Z)})";
        return TopoUtil.Typed(shape) switch
        {
            Face f => $"Face {f.GeometryKind} {R5(f.Area)} {center} {f.Edges().Count}",
            Edge e => $"Edge {e.GeometryKind} {R5(e.Length)} {center} {e.Vertices().Count}",
            Solid s => $"Solid {R5(s.Volume)} {center} {s.Faces().Count} {s.Edges().Count}",
            _ => $"Vertex {center}",
        };
    }

    static readonly (string Name, Func<ModelShape, Select, IEnumerable<Shape>> Of)[] Selectors =
    [
        ("faces", (s, sel) => s.Faces(sel).Value.AsShapes()),
        ("edges", (s, sel) => s.Edges(sel).Value.AsShapes()),
        ("vertices", (s, sel) => s.Vertices(sel).Value.AsShapes()),
        ("solids", (s, sel) => s.Solids(sel).Value.AsShapes()),
    ];

    static Dictionary<(string, Select), List<string>> Answers(ModelShape shape, Func<Shape, Shape>? restore = null)
    {
        var answers = new Dictionary<(string, Select), List<string>>();
        foreach (var (name, of) in Selectors)
            foreach (var selection in new[] { Select.Last, Select.New })
                answers[(name, selection)] = of(shape, selection)
                    .Select(s => SelectionSignature(restore is null ? s : restore(s))).Order().ToList();
        return answers;
    }

    static void AssertPlacedSelectionMatches(ModelShape original, ModelShape placed, Transform3D inverse)
    {
        var expected = Answers(original);
        var actual = Answers(placed, s =>
        {
            var transform = global::Kerf.Construction.ShapeTransforms.Transformed(s, inverse, copyGeometry: true).Value;
            return (transform.Shape);
        });
        foreach (var key in expected.Keys)
            Assert.True(expected[key].SequenceEqual(actual[key]), $"{key}: expected [{string.Join("; ", expected[key])}] but got [{string.Join("; ", actual[key])}]");
    }

    [Fact]
    public void RecordedPlacementsPreserveLastAndNewGeometry()
    {
        using var log = HistoryLog.Open();
        static Shape Snapshot(Shape shape) => shape.Located(shape.Placement);

        var recorded = CompoundObjects.Box(10, 10, 10) - CompoundObjects.Cylinder(2, 20);
        var originalHistory = recorded.History;
        Assert.NotNull(originalHistory);
        var originalInputs = (originalHistory.ExistingInputs.Select(Snapshot).ToList(), originalHistory.AddedInputs.Select(Snapshot).ToList());
        var inputSubshapes = ModelHistory.TrackedSubshapes([.. originalHistory.ExistingInputs, .. originalHistory.AddedInputs]);
        var rawMappings = inputSubshapes.Select(sub => (
            Original: Snapshot(sub),
            Modified: originalHistory.Modified(sub).Select(Snapshot).ToList(),
            Generated: originalHistory.Generated(sub).Select(Snapshot).ToList(),
            Removed: originalHistory.IsRemoved(sub))).ToList();
        var originalAnswers = Answers(recorded);

        var location = Placement.Translation(12, -8, 5) * Placement.Rotation(Angle.FromDegrees(13), Angle.FromDegrees(0), Angle.FromDegrees(29));
        var inverseLocation = location.Transform.Inverted();
        var operations = new List<(string Name, ModelShape Placed, Transform3D Inverse)>
        {
            ("positioning operator", location * recorded, inverseLocation),
            ("moved", recorded.Moved(location), inverseLocation),
            ("located", recorded.Located(location), inverseLocation),
        };

        var initialLocation = Placement.Translation(4, -3, 8) * Placement.Rotation(Angle.FromDegrees(17), Angle.FromDegrees(29), Angle.FromDegrees(-11));
        var starting = recorded.Located(initialLocation);
        var absoluteLocation = Placement.Translation(-9, 6, 13) * Placement.Rotation(Angle.FromDegrees(-23), Angle.FromDegrees(7), Angle.FromDegrees(41));
        operations.Add(("absolute location from placed source", starting.Located(absoluteLocation),
                        absoluteLocation.Transform.Inverted()));

        var firstLocation = Placement.Translation(9, 2, -6) * Placement.Rotation(Angle.FromDegrees(5), Angle.FromDegrees(37), Angle.FromDegrees(19));
        var secondLocation = Placement.Translation(-7, 12, 3) * Placement.Rotation(Angle.FromDegrees(-31), Angle.FromDegrees(13), Angle.FromDegrees(2));
        var repeated = recorded.Located(firstLocation).Located(secondLocation);
        operations.Add(("repeated absolute location", repeated, secondLocation.Transform.Inverted()));

        operations.Add(("rotated copy", recorded.Rotated(Axis3D.ZAxis, Angle.FromDegrees(31), transformGeometry: true), Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(-31)).Transform));

        var mirrorTransform = new Transform3D();
        var origin = Frame3D.YZ.Origin;
        var normal = Frame3D.YZ.ZDirection.ToDirection();
        var ax2 = new Frame3D(origin, normal);
        mirrorTransform = mirrorTransform.WithMirror(ax2);
        operations.Add(("mirror copy", recorded.Mirrored(Frame3D.YZ), mirrorTransform));

        var scaleInverse = new Transform3D();
        var centre = new Point3D(0, 0, 0);
        scaleInverse = scaleInverse.WithScale(centre, 0.5);
        operations.Add(("scale copy", recorded.Scaled(2), scaleInverse));

        foreach (var (name, placed, inverse) in operations)
        {
            try
            {
                AssertPlacedSelectionMatches(recorded, placed, inverse);
            }
            catch (Exception e)
            {
                throw new Xunit.Sdk.XunitException($"placement={name}: {e.Message}");
            }
        }

        Assert.Same(originalHistory, recorded.History);
        Assert.Equal(originalInputs.Item1.Count, originalHistory.ExistingInputs.Count);
        Assert.Equal(originalInputs.Item2.Count, originalHistory.AddedInputs.Count);
        Assert.True(originalHistory.ExistingInputs.Zip(originalInputs.Item1).All(p => p.First.IsSameAndOriented(p.Second)));
        Assert.True(originalHistory.AddedInputs.Zip(originalInputs.Item2).All(p => p.First.IsSameAndOriented(p.Second)));
        foreach (var (original, modified, generated, removed) in rawMappings)
        {
            var currentModified = originalHistory.Modified(original);
            var currentGenerated = originalHistory.Generated(original);
            Assert.Equal(modified.Count, currentModified.Length);
            Assert.Equal(generated.Count, currentGenerated.Length);
            Assert.True(currentModified.Zip(modified).All(p => p.First.IsSameAndOriented(p.Second)));
            Assert.True(currentGenerated.Zip(generated).All(p => p.First.IsSameAndOriented(p.Second)));
            Assert.Equal(removed, originalHistory.IsRemoved(original));
        }
        var warmAnswers = Answers(recorded);
        foreach (var key in originalAnswers.Keys)
            Assert.Equal(originalAnswers[key], warmAnswers[key]);
    }

    [Fact]
    public void UnrecordedAndEmptyPlacementsKeepNoHistory()
    {
        using var log = HistoryLog.Open();
        Shape[] shapes = [CompoundObjects.Box(2, 3, 4), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)), default(Solid)];
        var location = Placement.Translation(1, 2, 3);
        foreach (var shape in shapes)
            foreach (var placed in new[] { shape.Moved(location), shape.Located(location) })
                Assert.Null(placed.History);
    }

    [Fact]
    public void MergeReturnsSelfAndToleratesNone()
    {
        using var log = HistoryLog.Open();
        var history = new ModelHistory();
        Assert.Same(history, history.Merge(null));
        Assert.NotNull(history.Merge(new ModelHistory()));
    }

    [Fact]
    public void UnsupportedTypesAreNotTracked()
    {
        using var log = HistoryLog.Open();
        var history = new ModelHistory();
        var wire = _top.OuterWire().Value;
        Assert.Empty(history.Modified(wire));
        Assert.Empty(history.Generated(wire));
        Assert.False(history.IsRemoved(wire));
    }

    [Fact]
    public void Helpers()
    {
        using var log = HistoryLog.Open();
        var subs = ModelHistory.TrackedSubshapes([_box, new Shape()]);
        Assert.Equal(8 + 12 + 6 + 1, subs.Length);

    }
}

/// <summary>Select.Last and Select.New on the result of an Algebra operation.</summary>
public class AlgebraSelectTests
{
    [Fact]
    public void OperationsOtherThanBooleans()
    {
        var box = new Box(10, 10, 10);
        var rounded = Ops.Fillet(box, box.Edges().ParallelTo(Axis3D.ZAxis), 1).Value;
        Assert.Equal(4, rounded.Faces(Select.Last).Value.Count);
        Assert.Equal(16, rounded.Edges(Select.New).Value.Count);
    }

    [Fact]
    public void FusedSketch()
    {
        Sketch cross = CompoundObjects.Rectangle(8, 2);
        cross += CompoundObjects.Rectangle(2, 8);
        // the four points where the arms cross are new; the second rectangle's corners and the arms' surviving edges
        // are last
        Assert.Equal(4, cross.Vertices(Select.New).Value.Count);
        Assert.Equal(8, cross.Vertices(Select.Last).Value.Count);
        Assert.Empty(cross.Edges(Select.New).Value);
        Assert.Equal(6, cross.Edges(Select.Last).Value.Count);
        Assert.All(cross.Vertices(Select.New).Value, v => Assert.True(Math.Abs(v.X) == 1 && Math.Abs(v.Y) == 1));
    }

    [Fact]
    public void FusedPart()
    {
        var part = CompoundObjects.Box(10, 10, 10) + Placement.Translation(z: 5) * CompoundObjects.Cylinder(2, 5, onBase: true);
        var last = part.Faces(Select.Last).Value;
        Assert.Equal(2, last.Count);
        Assert.All(last, f => Assert.True(f.Center().Z > 5));
        Assert.Single(part.Solids(Select.New).Value);
    }

    [Fact]
    public void CutAndIntersectedParts()
    {
        var holed = CompoundObjects.Box(10, 10, 10) - CompoundObjects.Cylinder(1, 20);
        Assert.Single(holed.Faces(Select.Last).Value);
        Assert.Equal(GeometryKind.Cylinder, holed.Faces(Select.Last).Value[0].GeometryKind);
        Assert.Equal(2, holed.Edges(Select.New).Value.Count);
        var bar = CompoundObjects.Box(10, 10, 10) & CompoundObjects.Box(30, 2, 2);
        Assert.Equal(4, bar.Faces(Select.Last).Value.Count);
        Assert.Empty(bar.Faces(Select.New).Value);
    }

    [Fact]
    public void ChainedOperationsReportTheLastOne()
    {
        var three = CompoundObjects.Box(10, 10, 10)
                    + Placement.Translation(z: 5) * CompoundObjects.Cylinder(1, 5, onBase: true)
                    + Placement.Translation(5) * CompoundObjects.Sphere(1);
        Assert.Single(three.Faces(Select.Last).Value);
        Assert.Equal(GeometryKind.Sphere, three.Faces(Select.Last).Value[0].GeometryKind);
    }

    /// <summary>A multi-piece left operand: none of its untouched pieces is last.</summary>
    [Fact]
    public void EverythingOfSelfWasThereBefore()
    {
        var two = CompoundObjects.Rectangle(2, 2) + Placement.Translation(5) * CompoundObjects.Rectangle(2, 2);
        var plus = two + Placement.Translation(5) * CompoundObjects.Rectangle(1, 4);
        Assert.Equal(2, plus.Faces().Count);
        Assert.Single(plus.Faces(Select.Last).Value);
    }

    /// <summary>Connected edges are joined without a boolean; the join records too.</summary>
    [Fact]
    public void JoinedLines()
    {
        var bent = new Curve((Shape)global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value) + global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value;
        Assert.Equal(2, bent.Edges().Count);
        Assert.Single(bent.Edges(Select.Last).Value);
        Assert.Empty(bent.Edges(Select.New).Value);
        // both ends of the new line, including the one it shares with the old
        Assert.Equal(2, bent.Vertices(Select.Last).Value.Count);
        Assert.Empty(bent.Vertices(Select.New).Value);
        // collinear lines are cleaned into one edge, which still carries the record
        var straight = new Curve((Shape)global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value) + global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value;
        Assert.Single(straight.Edges());
        Assert.Single(straight.Edges(Select.Last).Value);
        Assert.Empty(straight.Vertices(Select.New).Value);
        // three edges joined into an empty curve: everything was brought in
        var chain = new Curve() + new Shape[]
        {
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 1, 0)).Value,
        };
        Assert.Equal(3, chain.Edges(Select.Last).Value.Count);
    }

    /// <summary>A sketch given its faces records nothing: asking what it made fails, as it's unknown, not none.</summary>
    [Fact]
    public void AShapeWithNoRecordCannotAnswer()
    {
        var made = CompoundObjects.Rectangle(8, 2).Vertices(Select.New);
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NoHistory, made.Error!.Code);
        Assert.Contains("no record", made.Error.Message);
        Assert.Equal(4, CompoundObjects.Rectangle(8, 2).Vertices().Count);
    }
}
