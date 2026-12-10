// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2977: a box query returns a box. A face whose surface can't be evaluated where its box would be searched (an
/// offset of a turned line across its axis, whose normal isn't defined at the apex) is held by its loose box, decided before
/// any search, and said: <c>measurement.box-fallback</c> on the checked box; a face beside it keeps its own box.
/// </summary>
public class BoxFallbackTests
{
    internal static Face AcrossTheApex() =>
        ValidFaceBoxSweepTests.Make(new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)),
                                                                            new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1),
                                    (-0.5, 0.5, -0.5877, 0.4123), -1, 0);

    private static Face OffTheApex() =>
        ValidFaceBoxSweepTests.Make(new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)),
                                                                            new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1),
                                    (0.3, 1.2, 0.4123, 1.4123), -1, 0);

    [Fact]
    public void A_face_that_cant_be_evaluated_is_held_by_its_loose_box_and_said()
    {
        Face face = AcrossTheApex();
        ShapeBox optimal = face.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Enclosure, optimal.Kind);
        Diagnostic warning = optimal.Reason!;
        Assert.Equal(MeasurementDiagnostics.BoxFallback, warning.Code);
        Assert.False(warning.IsError);
        // The optimal box is the face's loose box (its offset's basis grown by the distance): finite, and it holds the face
        BoundingBox loose = face.BoundsOrThrow(optimal: false);
        Assert.Equal(loose, optimal.Enclosure);
        Assert.False(optimal.Enclosure.IsInfinite);
        // The plain box gives the same, without a word, as every box read in the kernel does
        Assert.Equal(optimal.Enclosure, face.BoundsOrThrow(optimal: true));
    }

    [Fact]
    public void A_face_beside_it_keeps_its_own_box_and_the_warning_counts_the_one()
    {
        Face across = AcrossTheApex(), off = OffTheApex();
        var both = Compound.Create([across, off]);
        ShapeBox optimal = both.CheckedBounds(optimal: true);
        Diagnostic warning = optimal.Reason!;
        Assert.Equal(MeasurementDiagnostics.BoxFallback, warning.Code);
        Assert.True(warning.TryGetValue("faces", out double count) && count == 1, warning.Message);
        // The face off the apex is evaluable, so not said, and bounded by its edges: alone it gives no warning
        ShapeBox alone = off.CheckedBounds(optimal: true);
        Assert.True(alone.IsKnown);
        Assert.Null(alone.Reason);
        BoundingBox expected = across.BoundsOrThrow(optimal: false).Union(alone.Box);
        Assert.Equal(expected, optimal.Enclosure);
    }

    [Fact]
    public void Faces_bounded_on_several_threads_in_one_scope_are_each_counted_once()
    {
        // Decision 46006: the face being bounded is the thread's. Sixteen faces that fall back, each bounded twice, on the
        // pool's threads inside one scope that flows to them: sixteen faces, as when the face was the flow's; and a report
        // made on a thread bounding no face, while others are, counts on its own
        Face[] faces = [.. Enumerable.Range(0, 16).Select(_ => AcrossTheApex())];
        using BoxFallbacks.Scope watch = BoxFallbacks.Watch();
        Parallel.ForEach(faces, new ParallelOptions { MaxDegreeOfParallelism = 8 }, face =>
        {
            for (int k = 0; k < 2; k++)
            {
                var box = new Box();
                Kerf.Engine.Measurement.Bounds.AddOptimal(face, ref box, true, true, out _);
            }
        });
        Assert.Equal(16, watch.Recorded.Count);
        Parallel.Invoke(() => BoxFallbacks.Report("alone"), () =>
        {
            var box = new Box();
            Kerf.Engine.Measurement.Bounds.AddOptimal(AcrossTheApex(), ref box, true, true, out _);
        });
        Assert.Equal(18, watch.Recorded.Count);
    }

    [Fact]
    public void A_face_that_can_be_evaluated_gives_no_warning()
    {
        Face face = ValidFaceBoxSweepTests.Make(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5),
                                                (0.3, 1.5, -0.5, 0.5), 2, 0.3);
        Assert.True(face.CheckedBounds(optimal: true).IsKnown);
        Assert.True(face.CheckedBounds().IsKnown);
    }

    // A face whose surface's grid of points can't be evaluated: a revolution of an offset of a curve with a cusp, whose
    // normal isn't defined at the cusp (u = 1/2 of the section), which the optimal box's grid meets. The grid evaluator gives
    // an empty grid there, which the optimal sampler indexed past (OutOfRangeException, a fault the narrow catch let through)
    internal static Face OverTheCusp() =>
        ValidFaceBoxSweepTests.Make(new RevolutionSurface(new OffsetCurve3D(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]),
                                                                            0.1, new Direction3D(0, 1, 0)),
                                                          new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1))),
                                    (0.3, 1.5, 0.25, 0.75), -1, 0);

    [Fact]
    public void A_grid_that_cant_be_evaluated_falls_back_to_the_loose_box_and_is_said()
    {
        Face face = OverTheCusp();
        ShapeBox optimal = face.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Enclosure, optimal.Kind);
        Diagnostic warning = optimal.Reason!;
        Assert.Equal(MeasurementDiagnostics.BoxFallback, warning.Code);
        Assert.Contains("may be larger than the shape", warning.Message, StringComparison.Ordinal);
        Assert.Equal(face.BoundsOrThrow(optimal: false), optimal.Enclosure);
    }

    // A surface the loose box can only sample (a kind the bounds don't know), which can't be evaluated over a disc in the
    // middle of its range: the sampler meets it, and the face has no box at all
    internal sealed class HoledSurface(double shift = 0) : Surface
    {
        private static bool InHole(double u, double v) => (u - 0.5) * (u - 0.5) + (v - 0.5) * (v - 0.5) < 0.15 * 0.15;

        protected internal override void Transform(in Transform3D T) => throw new NotSupportedException();

        public override Geometry3D Copy() => new HoledSurface(shift);

        protected internal override void UReverse() => throw new NotSupportedException();

        protected internal override void VReverse() => throw new NotSupportedException();

        public override double UReversedParameter(double U) => 1 - U;

        public override double VReversedParameter(double V) => 1 - V;

        internal override void ParameterBounds(out double U1, out double U2, out double V1, out double V2) => (U1, U2, V1, V2) = (0, 1, 0, 1);

        public override bool IsUClosed => false;

        public override bool IsVClosed => false;

        public override bool IsUPeriodic => false;

        public override bool IsVPeriodic => false;

        public override Curve3D UIsoCurve(double U) => throw new NotSupportedException();

        public override Curve3D VIsoCurve(double V) => throw new NotSupportedException();

        public override Continuity Continuity => Continuity.CN;

        internal override bool IsCNu(int N) => true;

        internal override bool IsCNv(int N) => true;

        internal override Point3D EvalD0(double U, double V) =>
            InHole(U, V) ? throw new Kerf.Engine.Geometry.Objects.UndefinedValue3DException("HoledSurface") : new Point3D(U + shift, V + shift, 0.2 * U * V + shift);

        internal override ResD1 EvalD1(double U, double V) =>
            new() { Point = EvalD0(U, V), D1U = new Vector3D(1, 0, 0.2 * V), D1V = new Vector3D(0, 1, 0.2 * U) };

        internal override ResD2 EvalD2(double U, double V)
        {
            ResD1 a = EvalD1(U, V);
            return new() { Point = a.Point, D1U = a.D1U, D1V = a.D1V, D2U = new Vector3D(0, 0, 0), D2V = new Vector3D(0, 0, 0), D2UV = new Vector3D(0, 0, 0.2) };
        }

        internal override ResD3 EvalD3(double U, double V)
        {
            ResD2 a = EvalD2(U, V);
            var z = new Vector3D(0, 0, 0);
            return new() { Point = a.Point, D1U = a.D1U, D1V = a.D1V, D2U = a.D2U, D2V = a.D2V, D2UV = a.D2UV, D3U = z, D3V = z, D3UUV = z, D3UVV = z };
        }

        internal override Vector3D EvalDN(double U, double V, int Nu, int Nv)
        {
            _ = EvalD0(U, V);
            return (Nu, Nv) switch
            {
                (1, 0) => new Vector3D(1, 0, 0.2 * V),
                (0, 1) => new Vector3D(0, 1, 0.2 * U),
                (1, 1) => new Vector3D(0, 0, 0.2),
                _ => new Vector3D(0, 0, 0),
            };
        }
    }

    // The review's case (decision 2977): a hundred faces, one of which has no finite box that is proved. That face's box is
    // the whole space, said, so the shape's box is too: it holds every face, coarser, never short of one, and the warning
    // names the one face
    [Fact]
    public void A_face_with_no_finite_box_makes_its_shapes_box_whole_and_is_said()
    {
        Face good = ValidFaceBoxSweepTests.Make(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5),
                                                (0.3, 1.5, -0.5, 0.5), 2, 0.3);
        var faces = Enumerable.Range(0, 99).Select(k => (Shape)good.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(12 * (k % 10), 12 * (k / 10), 0)))))
                              .Append(ValidFaceBoxSweepTests.Make(new HoledSurface(), (0.1, 0.9, 0.1, 0.9), -1, 0)).ToList();
        var hundred = Compound.Create(faces);
        foreach (bool optimal in new[] { false, true })
        {
            Assert.True(hundred.BoundsOrThrow(optimal).IsInfinite, $"optimal {optimal}: the shape's box is finite, short of the face it can't bound");
            // The public box of a shape no finite box holds is a failure saying so (decision 60006)
            Assert.Equal(MeasurementDiagnostics.BoxUnknown, hundred.Bounds(optimal).Error!.Code);
            ShapeBox box = hundred.CheckedBounds(optimal);
            Assert.Equal(ShapeBoxKind.Unknown, box.Kind);
            Diagnostic warning = box.Reason!;
            Assert.Equal(MeasurementDiagnostics.BoxFallback, warning.Code);
            Assert.StartsWith("The box may be larger than the shape: a face held by a coarser enclosure", warning.Message, StringComparison.Ordinal);
            Assert.True(warning.TryGetValue("faces", out double count) && count == 1, $"optimal {optimal}: {warning.Message}");
        }
    }

    // Every box holds every face of its shape, none left out (the review's rounds 3 and 4): a shape of the faces that fall
    // back, one of which has no finite box at all and lies far from the rest, beside faces that don't, holds points sampled
    // on every face, loose and optimal; and with that face in it, the shape's box is the whole space. A face left out of
    // its shape's box fails both
    [Fact]
    public void A_shapes_box_holds_every_face()
    {
        var axis = new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var turned = new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var cusp = new RevolutionSurface(new OffsetCurve3D(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]),
                                                           0.1, new Direction3D(0, 1, 0)),
                                         new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1)));
        // The face with no finite box lies 50 off along each axis, beyond every other face, so a box leaving it out is short
        (Surface Surface, (double U1, double U2, double V1, double V2) Rect)[] made =
        [
            (new SphericalSurface(axis, 5), (0.3, 1.5, -0.5, 0.5)),
            (new OffsetSurface(turned, 1), (-0.5, 0.5, -0.5877, 0.4123)),
            (new OffsetSurface(turned, 1), (0.3, 1.2, 0.4123, 1.4123)),
            (cusp, (0.3, 1.5, 0.25, 0.75)),
            (new HoledSurface(50), (0.1, 0.9, 0.1, 0.9)),
        ];
        var faces = new List<Shape>();
        var points = new List<Point3D>();
        foreach (var (surface, r) in made)
        {
            faces.Add(ValidFaceBoxSweepTests.Make(surface, r, -1, 0));
            // The face's own points, over the rectangle it is made on, where the surface can be evaluated
            for (int i = 0; i <= 20; i++)
            {
                for (int j = 0; j <= 20; j++)
                {
                    try
                    {
                        Point3D p = surface.Value(r.U1 + (r.U2 - r.U1) * i / 20, r.V1 + (r.V2 - r.V1) * j / 20);
                        points.Add(p);
                    }
                    catch (Exception e) when (e is InvalidOperationException or Kerf.Engine.Foundation.DomainErrorException)
                    {
                        // A point where the surface isn't defined (the apex, the cusp, the hole) is no point of the face
                    }
                }
            }
        }
        var shape = Compound.Create(faces);
        foreach (bool optimal in new[] { false, true })
        {
            BoundingBox box = shape.BoundsOrThrow(optimal);
            // The public box of a shape no finite box holds is a failure saying so (decision 60006)
            Assert.Equal(MeasurementDiagnostics.BoxUnknown, shape.Bounds(optimal).Error!.Code);
            Assert.True(box.IsInfinite, $"optimal {optimal}: a face falls back to the whole space, and the shape's box is finite, {box.Minimum} to {box.Maximum}");
            ShapeBox said = shape.CheckedBounds(optimal);
            Assert.Equal(ShapeBoxKind.Unknown, said.Kind);
            Assert.Equal(MeasurementDiagnostics.BoxFallback, said.Reason!.Code);
            foreach (Point3D p in points)
            {
                Assert.True(p.X >= box.Minimum.X - 1e-7 && p.Y >= box.Minimum.Y - 1e-7 && p.Z >= box.Minimum.Z - 1e-7
                            && p.X <= box.Maximum.X + 1e-7 && p.Y <= box.Maximum.Y + 1e-7 && p.Z <= box.Maximum.Z + 1e-7,
                            $"optimal {optimal}: the shape's box {box.Minimum} to {box.Maximum} doesn't hold the face's point {p}");
            }
        }
    }
}
