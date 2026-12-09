// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2679: a shape's box as far as it is known (<see cref="ShapeBox"/>, the shapes' <c>CheckedBoundingBox</c>):
/// known, only an enclosure, or unknown, with the reason; its size throws where it isn't known; worked out once and kept
/// with a frozen shape's geometry; and reading it reports nothing to any scope open. Decision 2680: Kerf's default mesh
/// options cope with a box that isn't known. Every kind of fallback the kernel has is tried: a face that can't be evaluated
/// where its tight box reads it (an offset across an apex, a cusp's grid), a face with no finite box at all (a surface that
/// can't be evaluated over a hole in its range), and a face on a whole plane, which is unbounded by what it is.
/// </summary>
public class ShapeBoxTests
{
    private static Face Sphere() =>
        ValidFaceBoxSweepTests.Make(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5),
                                    (0.3, 1.5, -0.5, 0.5), 2, 0.3);

    private static Face Holed() => ValidFaceBoxSweepTests.Make(new BoxFallbackTests.HoledSurface(), (0.1, 0.9, 0.1, 0.9), -1, 0);

    private static Face WholePlane() =>
        ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)))).Value;

    private static void AssertUnknownThrown(Func<BoundingBox> read)
    {
        var e = Assert.ThrowsAny<InvalidOperationException>(() => read());
        Diagnostic d = Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(e);
        Assert.Equal(MeasurementDiagnostics.BoxUnknown, d.Code);
        Assert.True(d.IsError);
        Assert.Contains("isn't known", d.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_known_box_is_the_plain_box_to_the_bit()
    {
        foreach (Shape shape in new Shape[] { Sphere(), BoxFallbackTests.AcrossTheApex() })
        {
            foreach (bool optimal in new[] { false, true })
            {
                ShapeBox box = shape.CheckedBounds(optimal);
                if (!box.IsKnown)
                {
                    continue;
                }

                Assert.Equal(ShapeBoxKind.Known, box.Kind);
                Assert.Null(box.Reason);
                Assert.Equal(shape.Bounds(optimal).Value, box.Box);
                Assert.Equal(box.Box, box.Enclosure);
                Assert.True(box.TryGetBox(out BoundingBox got) && got == box.Box);
            }
        }

        // The sphere's both ways, the apex's loose box: each was read
        Assert.True(Sphere().CheckedBounds(optimal: true).IsKnown);
        Assert.True(BoxFallbackTests.AcrossTheApex().CheckedBounds(optimal: false).IsKnown);
    }

    [Fact]
    public void An_empty_shape_has_a_known_empty_box()
    {
        ShapeBox box = Compound.Create([]).CheckedBounds(optimal: true);
        Assert.True(box.IsKnown);
        Assert.True(box.Box.IsEmpty);
        Assert.Equal(box, default);
    }

    [Theory]
    [InlineData("apex")]
    [InlineData("cusp")]
    public void A_face_held_by_its_loose_box_is_an_enclosure_whose_size_isnt_known(string which)
    {
        Face face = which == "apex" ? BoxFallbackTests.AcrossTheApex() : BoxFallbackTests.OverTheCusp();
        ShapeBox box = face.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Enclosure, box.Kind);
        Assert.False(box.IsKnown);
        Assert.Equal(MeasurementDiagnostics.BoxFallback, box.Reason!.Code);
        Assert.True(box.Reason.TryGetValue("faces", out double faces) && faces == 1);
        Assert.Equal(face.Bounds(optimal: false).Value, box.Enclosure);
        Assert.True(box.TryGetEnclosure(out BoundingBox enclosure) && enclosure == box.Enclosure);
        Assert.False(box.TryGetBox(out _));
        AssertUnknownThrown(() => box.Box);
    }

    [Fact]
    public void A_face_with_no_finite_box_is_unknown_and_neither_size_nor_enclosure_is_given()
    {
        foreach (bool optimal in new[] { false, true })
        {
            ShapeBox box = Holed().CheckedBounds(optimal);
            Assert.Equal(ShapeBoxKind.Unknown, box.Kind);
            Assert.Equal(MeasurementDiagnostics.BoxFallback, box.Reason!.Code);
            Assert.True(box.Reason.TryGetValue("faces", out double faces) && faces == 1);
            Assert.False(box.TryGetEnclosure(out _));
            AssertUnknownThrown(() => box.Box);
            AssertUnknownThrown(() => box.Enclosure);
        }
    }

    // Unbounded by what it is, so no face fell back: unknown all the same, as the whole space is no size, and said so
    [Fact]
    public void A_face_on_a_whole_plane_is_unknown_and_said_with_no_face_fallen_back()
    {
        ShapeBox box = WholePlane().CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Unknown, box.Kind);
        Assert.Equal(MeasurementDiagnostics.BoxFallback, box.Reason!.Code);
        Assert.True(box.Reason.TryGetValue("faces", out double faces) && faces == 0);
        Assert.Contains("reaches infinity", box.Reason.Message, StringComparison.Ordinal);
    }

    // The box is kept with the shape: the reason goes with the value, to every reader, and no report escapes to a scope open
    // round a read, the first or a later one; the scope round it still hears its own reports after
    [Fact]
    public void Reading_the_box_reports_to_no_scope_open_and_every_reader_has_the_reason()
    {
        Face face = BoxFallbacks_fresh();
        using BoxFallbacks.Scope outer = BoxFallbacks.Watch();
        ShapeBox first = face.CheckedBounds(optimal: true);
        ShapeBox again = face.CheckedBounds(optimal: true);
        Assert.Equal(0, outer.Recorded.Count);
        Assert.Equal(first, again);
        Assert.Equal(MeasurementDiagnostics.BoxFallback, again.Reason!.Code);
        BoxFallbacks.Report("the scope round the read is the flow's again");
        Assert.Equal(1, outer.Recorded.Count);

        // The public box carries the reason in its result and reports to no scope (decision 60006); the engine's own read
        // still reports to the scope round it
        Assert.Equal(MeasurementDiagnostics.BoxFallback, Assert.Single(face.Bounds(optimal: true).Diagnostics).Code);
        Assert.Equal(1, outer.Recorded.Count);
        _ = face.BoundsOrThrow(optimal: true);
        Assert.Equal(2, outer.Recorded.Count);
    }

    private static Face BoxFallbacks_fresh() => BoxFallbackTests.AcrossTheApex();

    [Fact]
    public void A_moved_copy_has_its_own_box_and_each_is_kept()
    {
        Face face = Sphere();
        var moved = face.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(100, 0, 0))));
        ShapeBox here = face.CheckedBounds(optimal: true), there = moved.CheckedBounds(optimal: true);
        Assert.Equal(face.Bounds(optimal: true).Value, here.Box);
        Assert.Equal(moved.Bounds(optimal: true).Value, there.Box);
        Assert.NotEqual(here.Box, there.Box);
        // Asked again, each is its own still, past the four placements a shape keeps
        for (int k = 0; k < 8; k++)
        {
            var at = face.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(10 * k, 0, 0))));
            Assert.Equal(at.Bounds(optimal: true).Value, at.CheckedBounds(optimal: true).Box);
        }

        Assert.Equal(here, face.CheckedBounds(optimal: true));
        Assert.Equal(there, moved.CheckedBounds(optimal: true));
    }

    // Review 1: a caller that makes a new placement each time it moves a shared shape (a view rebuilding a node) mustn't fill
    // the shape's four places for good. The least recently read gives way: the placement read all along stays kept, and
    // each new one is kept while it is new
    [Fact]
    public void New_placements_push_out_the_least_recently_read_not_the_one_in_use()
    {
        Face face = Sphere();
        Assert.True(face.TShape()!.IsFrozen);
        var steady = face.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, 7))));
        Assert.Equal(steady.Bounds(optimal: true).Value, steady.CheckedBounds(optimal: true).Box);
        var moves = new List<Shape>();
        for (int k = 0; k < 12; k++)
        {
            // A new Placement each time, as a caller rebuilding a node makes
            var moved = face.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(10 * k, 0, 0))));
            moves.Add(moved);
            Assert.Equal(moved.Bounds(optimal: true).Value, moved.CheckedBounds(optimal: true).Box);
            Assert.True(ShapeBoxes.IsKept(moved, optimal: true, useTriangulation: false), $"move {k}");
            Assert.True(ShapeBoxes.IsKept(steady, optimal: true, useTriangulation: false), $"steady after move {k}");
            Assert.Equal(steady.Bounds(optimal: true).Value, steady.CheckedBounds(optimal: true).Box);
        }

        Assert.False(ShapeBoxes.IsKept(moves[0], optimal: true, useTriangulation: false));
        Assert.Equal(moves[0].Bounds(optimal: true).Value, moves[0].CheckedBounds(optimal: true).Box);
    }

    // Many threads asking the box of a shape no one has asked yet all get the box worked out alone
    [Fact]
    public void Threads_asking_at_once_get_the_same_box()
    {
        foreach (Func<Face> make in new Func<Face>[] { Sphere, BoxFallbackTests.AcrossTheApex, Holed })
        {
            Face face = make();
            ShapeBox alone = ShapeBoxes.Compute(make(), optimal: true, useTriangulation: false);
            var got = new ShapeBox[32];
            Parallel.For(0, got.Length, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => got[i] = face.CheckedBounds(optimal: true));
            Assert.All(got, b => Assert.Equal(alone.Kind, b.Kind));
            Assert.All(got, b => Assert.Equal(alone.Reason?.Message, b.Reason?.Message));
            if (alone.TryGetEnclosure(out BoundingBox expected))
            {
                Assert.All(got, b => Assert.Equal(expected, b.Enclosure));
            }
        }
    }

    // Decision 2680: Kerf's defaults, where the box isn't known
    [Fact]
    public void The_default_mesh_options_are_todays_where_the_box_is_known()
    {
        Face face = Sphere();
        Result<MeshOptions> options = Renderer.DefaultMeshOptions(face);
        Assert.Empty(options.Diagnostics);
        BoundingBox loose = face.Bounds(optimal: false).Value;
        double d = Math.Sqrt((loose.Maximum.X - loose.Minimum.X) * (loose.Maximum.X - loose.Minimum.X) + (loose.Maximum.Y - loose.Minimum.Y) * (loose.Maximum.Y - loose.Minimum.Y)
                             + (loose.Maximum.Z - loose.Minimum.Z) * (loose.Maximum.Z - loose.Minimum.Z));
        Assert.Equal(d / 1000, options.Value.LinearDeflection);
        Assert.Equal(0.3, options.Value.AngularDeflection?.Radians);
    }

    [Fact]
    public void The_default_deflection_of_an_enclosure_is_said()
    {
        Face face = BoxFallbackTests.AcrossTheApex();
        ShapeBox box = face.CheckedBounds(optimal: true);
        Result<double> deflection = Mesher.EstimatedDeflection(face, box, 1e-3);
        Diagnostic warning = Assert.Single(deflection.Diagnostics);
        Assert.Equal(MeshDiagnostics.DeflectionEstimated, warning.Code);
        Assert.Contains("a box larger than the shape", warning.Message, StringComparison.Ordinal);
        Assert.Contains(box.Reason!.Message, warning.Message, StringComparison.Ordinal);
        Assert.True(warning.TryGetValue("deflection", out double said) && said == deflection.Value);
        // The box's reason's count of faces fallen back, carried (review 1)
        Assert.True(box.Reason.TryGetValue("faces", out double fellBack) && fellBack > 0);
        Assert.True(warning.TryGetValue("faces", out double carried) && carried == fellBack);
        Vector3D size = box.Enclosure.Size;
        Assert.Equal(Math.Sqrt(size.X * size.X + size.Y * size.Y + size.Z * size.Z) * 1e-3, deflection.Value);
    }

    // No finite box: a share of its edges' extent, said; the mesh is made at it, not at a thousandth of 2e100
    [Fact]
    public void The_default_deflection_of_an_unknown_box_is_its_edges_extent_said()
    {
        Face face = Holed();
        Result<MeshOptions> options = Renderer.DefaultMeshOptions(face);
        Assert.True(options.IsSuccess);
        Diagnostic warning = Assert.Single(options.Diagnostics);
        Assert.Equal(MeshDiagnostics.DeflectionEstimated, warning.Code);
        Assert.Contains("extent of the shape's edges", warning.Message, StringComparison.Ordinal);
        Assert.Contains("finer or coarser", warning.Message, StringComparison.Ordinal);
        Assert.False(warning.TryGetValue("unbounded-edges", out _));
        // Each edge by its tight box, as Swarf's rule took it (review 1)
        BoundingBox edges = BoundingBox.Empty;
        foreach (Shape edge in face.SubShapes<Edge>())
        {
            edges = edges.Union(edge.Bounds(optimal: true).Value);
        }

        Vector3D size = edges.Size;
        Assert.Equal(Math.Sqrt(size.X * size.X + size.Y * size.Y + size.Z * size.Z) / 1000, options.Value.LinearDeflection!.Value, 12);
        Assert.InRange(options.Value.LinearDeflection!.Value, 1e-6, 1);
    }

    [Fact]
    public void No_default_deflection_is_had_for_a_whole_plane_and_a_picture_of_it_fails_saying_so()
    {
        Face plane = WholePlane();
        Result<MeshOptions> options = Renderer.DefaultMeshOptions(plane);
        Assert.True(options.IsFailure);
        Assert.Equal(MeshDiagnostics.DeflectionUnknown, options.Error!.Code);
        Assert.Contains("give a deflection", options.Error.Message, StringComparison.Ordinal);
        Result<RgbaImage> picture = plane.Render(Camera.Isometric);
        Assert.Equal(MeshDiagnostics.DeflectionUnknown, picture.Error!.Code);
    }

    [Fact]
    public void A_picture_with_an_estimated_deflection_carries_the_warning()
    {
        // The holed face meshes to no triangles (its surface can't be evaluated over the hole), said since decision 2742;
        // beside a sphere, the picture is of the sphere, with both warnings
        Shape both = Compound.Create([Holed(), Sphere()]).AsShape();
        Result<RgbaImage> picture = both.Render(Camera.Isometric);
        Assert.True(picture.IsSuccess);
        Assert.Contains(picture.Diagnostics, d => d.Code == MeshDiagnostics.DeflectionEstimated);
        Assert.Contains(picture.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
    }

    [Fact]
    public void A_picture_of_a_face_that_meshes_to_nothing_fails()
    {
        // An empty picture, as a success with only the estimate's warning, before decision 2742
        Result<RgbaImage> picture = Holed().Render(Camera.Isometric);
        Assert.True(picture.IsFailure);
        Assert.Equal(MeshDiagnostics.Failed, picture.Error!.Code);
    }
}
