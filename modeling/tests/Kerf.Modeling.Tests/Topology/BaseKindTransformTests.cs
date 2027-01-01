// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// A transformation that keeps no stored position true (a scale, a general matrix, splines) gives the base kind, keeping
/// everything else of the object (decision 3119); an assembly's children are transformed with it (decision 3123).
/// </summary>
public class BaseKindTransformTests
{
    private static readonly DiagnosticCode Earlier = new("test.earlier");

    private static T Warned<T>(T input) where T : ModelShape =>
        (T)Failures.Try<ModelShape>(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(Earlier, "an earlier step's warning"));
            return input;
        }).Value;

    private static readonly GeneralTransform3D Stretch = GeneralTransform3D.FromValues(new double[,]
    {
        { 2, 0, 0, 1 },
        { 0, 1, 0, 0 },
        { 0, 0, 1, 0 },
        { 0, 0, 0, 1 },
    });

    private static readonly GeneralTransform3D Turn = new(Transform3D.Rotation(Axis3D.ZAxis, Angle.FromDegrees(30)));

    // The static type of a call, as the compiler chose it
    private static Type Static<T>(T _) => typeof(T);

    [Fact]
    public void Each_kind_scales_to_its_base_kind_by_its_static_type_too()
    {
        var box = new Box(1, 2, 3);
        var polygon = new Polygon(new Point3D(0, 0, 0), new Point3D(3, 0, 0), new Point3D(1, 2, 0));
        var line = new Line(new Point3D(0, 0, 0), new Point3D(3, 4, 0));
        Assert.Equal(typeof(Part), Static(box.Scaled(2)));
        Assert.Equal(typeof(Part), Static(box.Scaled(new Vector3D(1, 2, 3))));
        Assert.Equal(typeof(Part), Static(box.TransformGeometry(Stretch)));
        Assert.Equal(typeof(Part), Static(box.TransformShape(Turn)));
        Assert.Equal(typeof(Part), Static(box.ToSplines()));
        Assert.Equal(typeof(Sketch), Static(polygon.Scaled(2)));
        Assert.Equal(typeof(Curve), Static(line.TransformGeometry(Stretch)));
        Assert.Equal(typeof(ModelShape), Static(((ModelShape)box).Scaled(2)));

        Assert.Equal(typeof(Part), box.Scaled(2).GetType());
        Assert.Equal(typeof(Part), box.Scaled(new Vector3D(1, 2, 3)).GetType());
        Assert.Equal(typeof(Part), box.TransformGeometry(Stretch).GetType());
        Assert.Equal(typeof(Part), box.TransformShape(Turn).GetType());
        Assert.Equal(typeof(Part), box.ToSplines().GetType());
        Assert.Equal(typeof(Sketch), polygon.Scaled(2).GetType());
        Assert.Equal(typeof(Sketch), polygon.ToSplines().GetType());
        Assert.Equal(typeof(Curve), line.TransformGeometry(Stretch).GetType());
        Assert.Equal(typeof(Curve), line.Scaled(new Vector3D(2, 1, 1)).GetType());
        // A ModelShape-typed object gives the base kind of what it is
        Assert.Equal(typeof(Part), ((ModelShape)box).Scaled(2).GetType());
        Assert.Equal(typeof(Sketch), ((ModelShape)polygon).TransformShape(Turn).GetType());
        // The geometry is what it was, only the class given up
        Assert.Equal(8 * 6, box.Scaled(2).Volume, 9);
        Assert.Equal(6.0 * 2, box.TransformGeometry(Stretch).Volume, 9);
    }

    [Fact]
    public void The_base_kind_keeps_label_colour_history_and_warnings()
    {
        var box = Warned(new Box(1, 2, 3)).WithLabel("lid").WithColor(new Color(1, 0, 0)).WithForConstruction();
        foreach (var made in new ModelShape[] { box.Scaled(2), box.Scaled(new Vector3D(2, 1, 1)), box.TransformGeometry(Stretch), box.TransformShape(Turn), box.ToSplines() })
        {
            Assert.Equal(typeof(Part), made.GetType());
            Assert.Equal("lid", made.Label);
            Assert.Equal(new Color(1, 0, 0), made.Color);
            Assert.True(made.ForConstruction);
            Assert.Contains(made.Warnings, w => w.Code == Earlier);
        }
        // A uniform scale carries the history as before (a transformation of the geometry)
        Assert.NotNull(box.Scaled(2).History);
    }

    // AsBaseKind copies the object's fields by name: one added to ModelShape later must be copied too, or listed here as
    // not, as _sinceBuilt is (a base kind keeps no positions)
    [Fact]
    public void Every_field_of_an_object_is_kept_in_its_base_kind()
    {
        var fields = typeof(ModelShape).GetFields(BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.DeclaredOnly);
        string[] known = ["_shape", "_historyAt", "_lineage", "_path", "_warnings", "_assurance", "_verified", "_sinceBuilt", "_tags", "_madeIn", "<Label>k__BackingField", "<Color>k__BackingField",
                          "<ForConstruction>k__BackingField", "<FileUnits>k__BackingField", "<History>k__BackingField"];
        Assert.Equal(known.Order(), fields.Select(f => f.Name).Order());

        var polygon = (Polygon)Warned(new Polygon(new Point3D(0, 0, 0), new Point3D(3, 0, 0), new Point3D(1, 2, 0)))
            .WithLabel("p").WithColor(new Color(0, 1, 0)).WithForConstruction().Moved(Placement.Translation(1, 2, 3));
        polygon = polygon.WithTag("corner", polygon.Vertices()[0]);
        Assert.NotEmpty(polygon.Tags);
        var based = polygon.AsBaseKind();
        Assert.Equal(typeof(Sketch), based.GetType());
        foreach (var field in fields)
        {
            if (field.Name == "_sinceBuilt")
                Assert.Null(field.GetValue(based));
            else
                Assert.True(Equals(field.GetValue(polygon), field.GetValue(based)), field.Name);   // the same reference, or value
        }
        var part = new Part(new Box(1, 1, 1).Shape);
        Assert.Same(part, part.AsBaseKind());
    }

    // Where the shape was made goes with it (_madeIn): a fault in a shape a step was given is its input's, also where the step reads it through its base kind
    [Fact]
    public void A_fault_given_is_still_the_inputs_once_taken_as_its_base_kind()
    {
        Shape wrong = WrongShapes.WithUndividedCrossing();
        ModelShape given = new Box(1, 1, 1).Placed(wrong);
        var made = Failures.Try(() => new Part(given.AsBaseKind().Shape));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code.Value == "kerf.faces-cross");
        // The same shape held by an object the step made itself is the step's
        Assert.Equal("kerf.faces-cross", Failures.Try(() => new Part(new Box(1, 1, 1).Rewrapped(wrong).AsBaseKind().Shape)).Error?.Code.Value);
    }

    // A nested assembly mirrored, or turned with its geometry, keeps each child where the assembly's compound has it: the
    // children are transformed too, in the assembly's own coordinates (decision 3123)
    [Fact]
    public void An_assemblys_children_follow_a_mirror_and_a_transformation_of_its_geometry()
    {
        var inner = new Assembly([new Box(1, 1, 1), Placement.Translation(3, 0, 0) * new Sphere(0.5)], "inner");
        var root = Placement.Translation(10, 0, 0) * new Assembly([Placement.Translation(0, 5, 0) * inner, new Cylinder(1, 2)], "root");
        var mirror = new Frame3D(new Point3D(2, 0, 0), new Direction3D(1, 1, 0));
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(1, 1, 1), new Direction3D(0, 0, 1)), Angle.FromDegrees(30));
        foreach (var (made, t, rigid) in new (Assembly, Transform3D, bool)[]
                 {
                     (root.Mirrored(mirror), Transform3D.Mirror(mirror), true),
                     (root.Rotated(new Axis3D(new Point3D(1, 1, 1), new Direction3D(0, 0, 1)), Angle.FromDegrees(30), transformGeometry: true), turn, true),
                     (root.TransformGeometry(new GeneralTransform3D(turn)), turn, false),
                     (root.TransformShape(new GeneralTransform3D(turn)), turn, false),
                     (root.Scaled(2, new Point3D(0, 0, 0)), new Transform3D().WithScale(new Point3D(0, 0, 0), 2), false),
                 })
        {
            var before = Leaves(root, Placement.Identity).ToList();
            var after = Leaves(made, Placement.Identity).ToList();
            Assert.Equal(before.Count, after.Count);
            foreach (var ((leafBefore, at), (leafAfter, now)) in before.Zip(after))
            {
                var expected = Centre(leafBefore.Shape.Located(at * leafBefore.Shape.Placement)).Transformed(t);
                var got = Centre(leafAfter.Shape.Located(now * leafAfter.Shape.Placement));
                Assert.True(expected.DistanceTo(got) < 1e-7, $"{leafBefore.GetType().Name}: expected {expected}, got {got}");
                if (rigid)
                    Assert.Equal(leafBefore.GetType(), leafAfter.GetType());
                else
                    Assert.True(leafAfter.GetType() == typeof(Part) || leafAfter is Assembly, leafAfter.GetType().Name);
            }
            // The compound holds what the children say: each leaf's solid where the compound has it
            var solids = made.Solids().Select(s => Centre(s)).ToList();
            Assert.Equal(after.Count, solids.Count);
            foreach (var (leaf, now) in after)
                Assert.Contains(solids, c => c.DistanceTo(Centre(leaf.Shape.Located(now * leaf.Shape.Placement))) < 1e-7);
            Assert.Equal("root", made.Label);
            // Only a rigid transformation is kept as the transform since built; after one that isn't, none (review 1, R1)
            if (!rigid)
                Assert.Null(made.SinceBuilt);
        }
        Assert.NotNull(root.SinceBuilt);
        Assert.Null(root.ToSplines().SinceBuilt);
    }

    private static Point3D Centre(Shape shape) => shape.Center(CenterOf.Mass)!.Value;

    // Each leaf with the placement of the assembly path above it
    private static IEnumerable<(ModelShape Leaf, Placement Above)> Leaves(ModelShape node, Placement above)
    {
        if (node is Assembly { Children.Count: > 0 } assembly)
        {
            var here = above * assembly.Shape.Placement;
            foreach (var child in assembly.Children)
                foreach (var leaf in Leaves(child, here))
                    yield return leaf;
        }
        else
            yield return (node, above);
    }
}
