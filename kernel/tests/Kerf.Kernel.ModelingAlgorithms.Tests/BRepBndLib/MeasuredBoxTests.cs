// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2798 (the owner's ruling of 6 December 2026): where a shape's box asked falls back, it is measured from a fine
/// mesh of the faces that fell back, grown by the deflection the mesh is kept to: <see cref="ShapeBoxKind.Measured"/>, a
/// size to within its <see cref="ShapeBox.Tolerance"/>, said by its note <c>measurement.box-measured</c>; where the mesh
/// fails or can't keep to its deflection, the box stays as it was. Decision 2799: in relative mode the rule for faces
/// meshed to no area asks no face a share of an open box.
/// </summary>
public class MeasuredBoxTests(ITestOutputHelper output)
{
    private static Surface OffsetCone() =>
        new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)),
                                                new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1);

    // An offset by 1 of a cone, a whole turn from its apex: a thickened cone's tip. The box can't prove the apex off the face,
    // so it falls back to the face's loose box, 2.58 by 2.58 by 2.29 where the face is 1.41 by 1.41 by 0.29
    internal static Face ApexOnItsEdge() =>
        ShapeFactory.FromSurface(OffsetCone(), (new Interval(0, 2 * Math.PI), new Interval(0, 0.4123)), checkResult: false).Value;

    // Part of a turn from the apex: its edge at the apex is a curve its vertices leave (the offset isn't defined there), so the
    // mesher keeps the face to 0.70 only, whatever the deflection asked: no size
    private static Face PartOfATurn() =>
        ShapeFactory.FromSurface(OffsetCone(), (new Interval(-0.5, 0.5), new Interval(0, 0.4123)), checkResult: false).Value;

    // The review's face across the apex: the offset flips there, so the surface is two sheets; its mesh is further from it
    // than the deflection at every deflection tried
    private static Face AcrossTheApexAsMade() =>
        ShapeFactory.FromSurface(OffsetCone(), (new Interval(-0.5, 0.5), new Interval(-0.5877, 0.4123)), checkResult: false).Value;

    private static Face Sphere() =>
        ValidFaceBoxSweepTests.Make(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5),
                                    (0.3, 1.5, -0.5, 0.5), 2, 0.3);

    private static Face Holed() => ValidFaceBoxSweepTests.Make(new BoxFallbackTests.HoledSurface(), (0.1, 0.9, 0.1, 0.9), -1, 0);

    // The face's surface sampled densely over its parameters' range (every point of it lies on the face, a rectangle in
    // its parameters)
    private static BoundingBox Sampled(Face face, int n = 400)
    {
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        Surface surface = Tool.Surface(face, out Placement placement)!;
        BoundingBox box = BoundingBox.Empty;
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                box = box.Including(surface.Value(u1 + (u2 - u1) * i / n, v1 + (v2 - v1) * j / n).Transformed(placement.Transform));
            }
        }

        return box;
    }

    private static double Volume(in BoundingBox b) => b.Size.X * b.Size.Y * b.Size.Z;

    [Theory]
    [InlineData("as made")]
    [InlineData("moved and turned")]
    public void A_face_whose_box_fell_back_is_measured_to_within_its_tolerance(string which)
    {
        Face face = which == "as made" ? ApexOnItsEdge()
            : ShapeCasts.Face(ApexOnItsEdge().Moved(new Placement(Transform3D.Translation(new Vector3D(3, -2, 7))
                .Multiplied(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 1, 0)), Angle.FromRadians(0.7))))));
        ShapeBox asked = ShapeBoxes.Asked(face, optimal: true, useTriangulation: false);
        Assert.Equal(ShapeBoxKind.Enclosure, asked.Kind);

        ShapeBox box = face.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Measured, box.Kind);
        Assert.False(box.IsKnown);
        Assert.True(box.TryGetBox(out BoundingBox size));
        Assert.Equal(size, box.Box);
        Assert.Equal(size, box.Enclosure);

        // Its tolerance: a ten-thousandth of the estimate's size, or of the face's own where the estimate was far larger
        double diagonal = size.Size.Magnitude;
        Assert.InRange(box.Tolerance, 1e-9, 1e-3 * diagonal);

        // It holds the surface, and no side of it is more than the tolerance past the surface's (the sample's sides are the
        // surface's to within the sample's spacing, far below the tolerance on these faces)
        BoundingBox sample = Sampled(face);
        output.WriteLine($"{which}: measured {size} to within {box.Tolerance:G4}; sampled {sample}; enclosure {asked.Enclosure}");
        double[] past =
        [
            sample.Minimum.X - size.Minimum.X, sample.Minimum.Y - size.Minimum.Y, sample.Minimum.Z - size.Minimum.Z,
            size.Maximum.X - sample.Maximum.X, size.Maximum.Y - sample.Maximum.Y, size.Maximum.Z - sample.Maximum.Z,
        ];
        Assert.All(past, p => Assert.InRange(p, 0, 1.5 * box.Tolerance));

        // Far tighter than the enclosure it replaces
        Assert.True(Volume(asked.Enclosure) > 10 * Volume(size), $"{Volume(asked.Enclosure)} against {Volume(size)}");

        // The note: what was measured, to what, the bound sampled (an offset's), and why the box asked fell back
        Diagnostic note = box.Reason!;
        Assert.Equal(MeasurementDiagnostics.BoxMeasured, note.Code);
        Assert.False(note.IsError);
        Assert.True(note.TryGetValue("tolerance", out double tolerance) && tolerance == box.Tolerance);
        Assert.True(note.TryGetValue("faces", out double faces) && faces == 1);
        Assert.True(note.TryGetValue("proven", out double proven) && proven == 0);
        Assert.Contains("not proven", note.Message, StringComparison.Ordinal);
        Assert.Contains(asked.Reason!.Message, note.Message, StringComparison.Ordinal);
        Assert.Contains("measured to within", box.ToString(), StringComparison.Ordinal);
    }

    // The fine mesh it is measured from: its points' box, grown by the tolerance, is the measured box, cut to the enclosure
    [Fact]
    public void The_measured_box_is_the_fine_mesh_grown_by_its_tolerance()
    {
        Face face = ApexOnItsEdge();
        ShapeBox box = face.CheckedBounds(optimal: true);
        ShapeMesh mesh = face.Mesh(new MeshOptions { LinearDeflection = box.Tolerance }).Value;
        BoundingBox points = mesh.PointBox();
        BoundingBox measured = box.Box;
        // The edges' tight boxes are joined too: each lies on its curve, which lies within the tolerance of the mesh (to a
        // part in ten million of the face, a tight box's own gap)
        double slack = 1e-7 * measured.Size.Magnitude;
        foreach (var (a, b) in new[]
                 {
                     (points.Minimum.X, measured.Minimum.X), (points.Minimum.Y, measured.Minimum.Y), (points.Minimum.Z, measured.Minimum.Z),
                     (measured.Maximum.X, points.Maximum.X), (measured.Maximum.Y, points.Maximum.Y), (measured.Maximum.Z, points.Maximum.Z),
                 })
        {
            Assert.InRange(a - b, 0, box.Tolerance + slack);
        }
    }

    // The loose box asked of the same face is known (its basis grown by the offset): measuring runs only where the box asked
    // falls back, and a known box is the plain box to the bit
    [Fact]
    public void A_known_box_isnt_measured()
    {
        Face face = ApexOnItsEdge();
        ShapeBox loose = face.CheckedBounds(optimal: false);
        Assert.Equal(ShapeBoxKind.Known, loose.Kind);
        Assert.Equal(0.0, loose.Tolerance);
        Assert.Equal(face.Bounds(optimal: false).Value, loose.Box);
        ShapeBox sphere = Sphere().CheckedBounds(optimal: true);
        Assert.True(sphere.IsKnown);
        Assert.Equal(Sphere().Bounds(optimal: true).Value, sphere.Box);
    }

    // Where the mesh can't keep to its deflection, or fails, the box stays as it was: an enclosure or unknown, refused as a size
    [Fact]
    public void Where_the_mesh_fails_or_misses_its_deflection_the_box_stays_as_it_was()
    {
        // Across the apex, as the review made it: deflection-exceeded at every deflection
        ShapeBox across = AcrossTheApexAsMade().CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Enclosure, across.Kind);
        Assert.Equal(MeasurementDiagnostics.BoxFallback, across.Reason!.Code);
        Assert.Equal(double.PositiveInfinity, across.Tolerance);

        // Across the apex, as the kernel's test makes it: its edges interpolate the jump between the sheets, tolerance 1.5,
        // so its mesh is kept to 3 at least on a face 2.9 across
        ShapeBox made = BoxFallbackTests.AcrossTheApex().CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Enclosure, made.Kind);

        // From the apex, part of a turn: the mesh is kept to 0.70, a fifth of the face's size
        Assert.Equal(ShapeBoxKind.Enclosure, PartOfATurn().CheckedBounds(optimal: true).Kind);

        // The cusp's revolved offset and the holed surface: no triangles
        Assert.Equal(ShapeBoxKind.Enclosure, BoxFallbackTests.OverTheCusp().CheckedBounds(optimal: true).Kind);
        foreach (bool optimal in new[] { true, false })
        {
            ShapeBox holed = Holed().CheckedBounds(optimal);
            Assert.Equal(ShapeBoxKind.Unknown, holed.Kind);
            Assert.Equal(MeasurementDiagnostics.BoxFallback, holed.Reason!.Code);
            Assert.ThrowsAny<InvalidOperationException>(() => holed.Box);
        }
    }

    // A whole plane isn't finite by what it is, with no face fallen back: nothing to measure
    [Fact]
    public void A_box_not_finite_with_no_face_fallen_back_isnt_measured()
    {
        Face plane = ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)))).Value;
        ShapeBox box = plane.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Unknown, box.Kind);
        Assert.True(box.Reason!.TryGetValue("faces", out double faces) && faces == 0);
    }

    // A shape of several faces: those whose boxes are known as they are, the one that fell back measured
    [Fact]
    public void A_shape_is_measured_face_by_face()
    {
        Face apex = ApexOnItsEdge(), sphere = Sphere();
        Shape both = Compound.Create([apex, sphere]).AsShape();
        ShapeBox box = both.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Measured, box.Kind);
        ShapeBox face = apex.CheckedBounds(optimal: true);
        Assert.Equal(face.Box.Union(sphere.CheckedBounds(optimal: true).Box), box.Box);
        Assert.Equal(face.Tolerance, box.Tolerance);
        Assert.True(box.Reason!.TryGetValue("faces", out double faces) && faces == 1);

        // Two of it, one moved: each measured, at its place
        Shape moved = apex.Moved(new Placement(Transform3D.Translation(new Vector3D(10, 0, 0))));
        ShapeBox two = Compound.Create([apex, moved]).AsShape().CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Measured, two.Kind);
        Assert.True(two.Reason!.TryGetValue("faces", out double count) && count == 2);
        Assert.Equal(face.Box.Maximum.X + 10, two.Box.Maximum.X, 12);

        // Beside a face that can't be measured, or a line with no finite box, the shape's box stays as it was
        Assert.Equal(ShapeBoxKind.Enclosure, Compound.Create([apex, BoxFallbackTests.OverTheCusp()]).AsShape().CheckedBounds(optimal: true).Kind);
        Shape line = ShapeFactory.FromCurve(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0))).Value;
        ShapeBox withLine = Compound.Create([apex, line]).AsShape().CheckedBounds(optimal: true);
        Assert.NotEqual(ShapeBoxKind.Measured, withLine.Kind);
        Assert.NotEqual(ShapeBoxKind.Known, withLine.Kind);
    }

    // Kept with the shape as any box is; reading it reports nothing to any scope open, the meshing included
    [Fact]
    public void A_measured_box_is_kept_and_reading_it_reports_nothing()
    {
        Face face = ApexOnItsEdge();
        using BoxFallbacks.Scope outer = BoxFallbacks.Watch();
        ShapeBox first = face.CheckedBounds(optimal: true);
        Assert.True(ShapeBoxes.IsKept(face, optimal: true, useTriangulation: false));
        ShapeBox again = face.CheckedBounds(optimal: true);
        Assert.Equal(first, again);
        Assert.Equal(0, outer.Recorded.Count);
        Assert.Equal(ShapeBoxKind.Measured, again.Kind);
    }

    // Many threads asking at once, on shapes no one has asked yet, get the box measured alone
    [Fact]
    public void Threads_asking_at_once_get_the_same_measured_box()
    {
        ShapeBox alone = ShapeBoxes.Compute(ApexOnItsEdge(), optimal: true, useTriangulation: false);
        ShapeBox aloneLoose = ShapeBoxes.Compute(ApexOnItsEdge(), optimal: false, useTriangulation: false);
        Assert.Equal(ShapeBoxKind.Measured, alone.Kind);
        for (int round = 0; round < 6; round++)
        {
            Face face = ApexOnItsEdge();
            Shape moved = face.Moved(new Placement(Transform3D.Translation(new Vector3D(round, 0, 0))));
            var got = new ShapeBox[32];
            var gotMoved = new ShapeBox[32];
            // Threads of their own, released together, so the first reads race for the unasked shape (a barrier inside a
            // parallel loop waits for ever where the pool gives the loop fewer threads)
            using var start = new Barrier(got.Length);
            var threads = Enumerable.Range(0, got.Length).Select(i => new Thread(() =>
            {
                start.SignalAndWait();
                got[i] = i % 3 == 2 ? face.CheckedBounds(optimal: false) : face.CheckedBounds();
                gotMoved[i] = moved.CheckedBounds(optimal: true);
            })).ToList();
            threads.ForEach(t => t.Start());
            threads.ForEach(t => t.Join());
            for (int i = 0; i < got.Length; i++)
            {
                Assert.Equal(i % 3 == 2 ? aloneLoose : alone, got[i]);
                Assert.Equal(ShapeBoxKind.Measured, gotMoved[i].Kind);
                Assert.Equal(gotMoved[0], gotMoved[i]);
            }

            Assert.Equal(alone.Box.Minimum.X + round, gotMoved[0].Box.Minimum.X, 9);
        }
    }

    // The default mesh options of a measured shape: a thousandth of the measured box, said as taken from it
    [Fact]
    public void The_default_deflection_of_a_measured_box_is_said()
    {
        Face face = ApexOnItsEdge();
        ShapeBox loose = face.CheckedBounds(optimal: false);
        Assert.True(loose.IsKnown);
        ShapeBox tight = face.CheckedBounds(optimal: true);
        Result<double> deflection = Mesher.EstimatedDeflection(face, tight, 1e-3);
        Diagnostic warning = Assert.Single(deflection.Diagnostics);
        Assert.Equal(MeshDiagnostics.DeflectionEstimated, warning.Code);
        Assert.Contains("measured from a mesh", warning.Message, StringComparison.Ordinal);
        Assert.Equal(tight.Box.Size.Magnitude * 1e-3, deflection.Value, 15);
    }

    // The ShapeBox's members for each kind
    [Fact]
    public void Each_kind_says_its_tolerance()
    {
        Assert.Equal(0.0, default(ShapeBox).Tolerance);
        ShapeBox measured = ApexOnItsEdge().CheckedBounds(optimal: true);
        ShapeBox enclosure = BoxFallbackTests.OverTheCusp().CheckedBounds(optimal: true);
        ShapeBox unknown = Holed().CheckedBounds(optimal: true);
        Assert.True(measured.Tolerance is > 0 and < double.PositiveInfinity);
        Assert.Equal(double.PositiveInfinity, enclosure.Tolerance);
        Assert.Equal(double.PositiveInfinity, unknown.Tolerance);
        Assert.NotEqual(measured, ShapeBoxes.Asked(ApexOnItsEdge(), optimal: true, useTriangulation: false));
        Assert.False(enclosure.TryGetBox(out _));
        Assert.True(measured.TryGetEnclosure(out _));
    }

    // Decision 2799 (the empty-faces review's SHOULD 1): in relative mode a face is asked the share of its size; where its
    // box is open (the holed face's: its surface can't be evaluated where its box reads it), the share of its mesh's extent,
    // not of the whole space, so a face meshed to no area is said whatever its box
    [Fact]
    public void A_face_whose_box_is_open_is_asked_a_share_of_its_mesh()
    {
        Face holed = Holed();
        var open = new Engine.Geometry.Bounds.Box();
        Engine.Measurement.Bounds.Add(holed, ref open, false);
        Assert.True(open.IsOpen || open.IsWhole, "The holed face's box isn't open");

        // A triangulation of no area across the face: three nodes on one line, 0.8 long
        var strip = new Triangulation(3, 1, hasUVNodes: false);
        strip.SetNode(1, new Point3D(0.1, 0.1, 0));
        strip.SetNode(2, new Point3D(0.5, 0.5, 0));
        strip.SetNode(3, new Point3D(0.9, 0.9, 0));
        strip.SetTriangle(1, new Triangle1(1, 2, 3));
        double asked = IncrementalMesh.RelativeAsked(holed, 0.1, strip);
        Assert.Equal(0.5 * 0.8 * 0.1, asked, 12);
        // It was a share of 2e100
        Assert.True(Deflection.ComputeAbsoluteDeflection(holed, 0.1, -1.0) > 1e98);

        // A face whose box is finite is asked as the mesher asks it
        Face sphere = Sphere();
        Assert.Equal(Deflection.ComputeAbsoluteDeflection(sphere, 0.1, -1.0), IncrementalMesh.RelativeAsked(sphere, 0.1, strip));
    }

    /// <summary>
    /// The invariant a measured box rests on, checked where it can be: every face of the box sweep whose tight box is known
    /// (decision 2977's cases: every family of surfaces, in each frame's variant, past an end and inside, and the special
    /// cases) is measured as a face that fell back would be, and the measured box must hold the known box and lie no more than
    /// its tolerance past it on any side. By default the sweep's smoke cases; KERF_BOX_SWEEP=4 every fourth case of them all,
    /// KERF_BOX_SWEEP=1 every one.
    /// </summary>
    [Fact]
    public void A_measured_box_holds_the_known_box_and_is_within_its_tolerance_of_it()
    {
        string? mode = Environment.GetEnvironmentVariable("KERF_BOX_SWEEP");
        int stride = mode == "1" ? 1 : 4, index = 0, measured = 0, refused = 0, unjudged = 0;
        var smoke = new HashSet<string>(ValidFaceBoxSweepTests.Smoke, StringComparer.Ordinal);
        var chosen = ValidFaceBoxSweepTests.Cases().Where(c => mode is "1" or "4" ? index++ % stride == 0 : smoke.Contains(c.Name)).ToList();
        var wrong = new System.Collections.Concurrent.ConcurrentBag<string>();
        var lines = new string?[chosen.Count];
        Parallel.For(0, chosen.Count, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
        {
            ValidFaceBoxSweepTests.SweepCase c = chosen[i];
            Face face;
            try
            {
                face = ValidFaceBoxSweepTests.Make(c.Make(), c.Rect, c.Arched, c.Share, c.Move);
            }
            catch (InvalidOperationException)
            {
                return;
            }

            // A face whose tight box is known, measured as a face that fell back would be; and a face whose box fell back
            // (the tight or the loose box) and was measured, as it is
            ShapeBox known = ShapeBoxes.Asked(face, optimal: true, useTriangulation: false);
            ShapeBox? got = null;
            string which = "known, measured";
            foreach (bool optimal in new[] { true, false })
            {
                if (face.CheckedBounds(optimal) is { Kind: ShapeBoxKind.Measured } fell)
                {
                    (got, which) = (fell, optimal ? "tight box fell back" : "loose box fell back");
                }
            }

            if (got is null)
            {
                if (!known.IsKnown || known.Box.IsEmpty)
                {
                    return;
                }

                got = MeasuredBoxes.OfFace(face, known, optimal: true);
            }

            if (got is not { } box)
            {
                Interlocked.Increment(ref refused);
                lines[i] = $"{c.Name}: not measured";
                return;
            }

            Interlocked.Increment(ref measured);
            // The sweep's truth evaluates a placed face's surface copied to its place; an offset of a cone past its apex,
            // copied, evaluates the other nappe (1 away at an offset of 0.5), where the face's mesh and edges follow the
            // surface as placed: such a face can't be judged here, and is listed
            if (!face.Placement.IsIdentity && CopyStrays(face) is { } strays)
            {
                Interlocked.Increment(ref unjudged);
                lines[i] = $"{c.Name} ({which}): not judged, its surface copied to its place evaluates {strays:G3} from it placed";
                return;
            }

            // The face's own points, the sweep's truth (its surface over its region and its edges' curves, refined, with the
            // most the sampling may miss by), as six signed extremes
            var (surface, curves, _, edgeBound, insideBound) = ValidFaceBoxSweepTests.Truth(face, ValidFaceBoxSweepTests.Region(c));
            double[] reach = [.. surface.Zip(curves, Math.Max)];
            BoundingBox m = box.Box, k = known.IsKnown ? known.Box : m;
            double[] signed = [-m.Minimum.X, -m.Minimum.Y, -m.Minimum.Z, m.Maximum.X, m.Maximum.Y, m.Maximum.Z];
            double[] knownSigned = [-k.Minimum.X, -k.Minimum.Y, -k.Minimum.Z, k.Maximum.X, k.Maximum.Y, k.Maximum.Z];
            // An edge's tight box may lie past its curve by a part in ten million of the face (its own search's gap)
            double size = m.Size.Magnitude, slack = 1e-7 * Math.Max(1, size), miss = Math.Max(edgeBound, insideBound);
            double shortBy = Enumerable.Range(0, 6).Max(n => reach[n] - signed[n]);
            double pastBy = Enumerable.Range(0, 6).Max(n => signed[n] - reach[n]);
            double pastKnown = Enumerable.Range(0, 6).Max(n => signed[n] - knownSigned[n]);
            lines[i] = $"{c.Name} ({which}): tolerance {box.Tolerance:G4}, short of the face by {shortBy:G3}, past it by {pastBy:G3} (the sample may miss {miss:G2}), past the known box by {pastKnown:G3}";
            // A loose box holds the face's tolerance too
            double loose = which.StartsWith("loose", StringComparison.Ordinal) ? Tool.Tolerance(face) : 0.0;
            if (shortBy > slack || pastBy > box.Tolerance + loose + miss + slack)
            {
                wrong.Add(lines[i]!);
            }
        });
        foreach (string? line in lines)
        {
            if (line is not null)
            {
                output.WriteLine(line);
            }
        }

        output.WriteLine($"{measured} measured ({unjudged} of them not judged), {refused} not measured, of {chosen.Count}");
        Assert.True(measured > 0);
        Assert.Empty(wrong);
    }

    // How far the face's surface copied to its place (as the sweep's truth takes it) evaluates from the surface placed, over a
    // grid of its range, where that is more than a part in a million of the face; null where they agree
    private static double? CopyStrays(Face face)
    {
        Surface surface = Tool.Surface(face, out Placement placed)!;
        var copy = (Surface)surface.Transformed(placed.Transform);
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        double worst = 0, size = 0;
        for (int i = 0; i <= 16; i++)
        {
            for (int j = 0; j <= 16; j++)
            {
                double u = u1 + (u2 - u1) * i / 16, v = v1 + (v2 - v1) * j / 16;
                try
                {
                    Point3D p = surface.Value(u, v).Transformed(placed.Transform);
                    worst = Math.Max(worst, p.DistanceTo(copy.Value(u, v)));
                    size = Math.Max(size, p.DistanceTo(surface.Value(u1, v1).Transformed(placed.Transform)));
                }
                catch (Exception e) when (e is not OutOfMemoryException)
                {
                    // A point the surface can't evaluate (an offset's undefined normal) is no evidence either way
                }
            }
        }

        return worst > 1e-6 * Math.Max(1, size) ? worst : null;
    }
}
